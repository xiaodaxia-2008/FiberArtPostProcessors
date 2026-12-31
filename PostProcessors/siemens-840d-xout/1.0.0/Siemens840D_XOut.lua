-- Siemens SINUMERIK 840D sl CCXOUT multi-file AFP postprocessor (LuaJIT)
-- Generates:
--   <prog_name>/Main.mpf
--   <prog_name>/Ply1.spf ... PlyN.spf
--   <prog_name>/<prog_name>_XOUT.spf
--
-- Reference:
--   - SINUMERIK 840D sl Compile-Cycle CCXOUT ("XOUT Extrapolated Outputs")
--   - Leading axis: FEED (monotonically increasing cumulative layup arc length per ply [mm])
--   - Output signals per tow: Start (feed/restart), Cut (cutter), Clamp (clamping)

config.file_suffix = ".mpf"

-- ============================================================================
-- Machine & XOUT configuration (customize to match target 840D sl cell)
-- ============================================================================
local CFG = {
    wpd_dir = "/_N_WKS_DIR/_N_MTI_WPD/",
    euler_seq = "ZYX",              -- TRAORI orientation Euler sequence
    default_num_tows = 8,           -- fallback when ply_params.head.num_tows_of_placement_head is absent
    r_param_start = 200,            -- first R-parameter index for XOUT tables
    max_r_param = 9999,             -- controller $MC_MM_NUM_R_PARAM upper bound
    max_total_switches = 32500,     -- CCXOUT hard limit (Alarm 75171 error-ID 9)

    -- Output layout mode:
    --   "multi_file":  <prog_name>/Main.mpf + Ply1..N.spf + <prog_name>_XOUT.spf
    --   "single_file": single combined <export_path>.mpf without external CALLs
    output_mode = "multi_file",

    -- Cutter toggle strategy:
    --   "hold_until_next_start": initial Cut=1 (closed), opens at Start, closes at Cut
    --                            (matches MTI/R300 sample; avoids high-speed CCXOUT overlap).
    --   "pulse":                 initial Cut=0 (open), closes at Cut, opens at Cut + cut_pulse_mm.
    cut_mode = "hold_until_next_start",
    cut_pulse_mm = 10.0,

    -- Clamp relative offsets [mm] around Start ON and Cut ON (matches +/-2 mm sample timing)
    clamp_start_offset_mm = 2.0,
    clamp_cut_offset_mm = -2.0,

    -- Per-fiber fine calibration offsets [mm], 1-based fiber index:
    -- e.g. [1] = { start = 0.0, cut = 0.0, clamp = 0.0 }
    fiber_offsets = {},

    min_switch_delta_mm = 0.001,

    default_force = 600.0,
    parking_feed_mm_min = 30000,
    rapid_feed_mm_min = 24000,
    approach_feed_mm_min = 6000,
    default_layup_feed_mm_min = 12000,

    -- Axis names in 840D NC blocks
    robot_axes = { "A_1", "A_2", "A_3", "A_4", "A_5", "A_6" },
    track_axis = "TRACK",
    positioner_axis = "POS1",
    feed_axis = "FEED",

    enable_trace = false,
}

-- ============================================================================
-- Interactive parameter prompt (falls back to CFG defaults in headless mode)
-- ============================================================================
local user_params = fa.prompt("西门子 840D CCXOUT 导出参数", {
    {
        key = "output_mode",
        label = "程序输出格式",
        type = "enum",
        default = CFG.output_mode,
        options = { "multi_file", "single_file" },
    },
    { key = "wpd_dir", label = "840D 工件目录 (WPD)", type = "string", default = CFG.wpd_dir },
    { key = "r_param_start", label = "R 参数起始编号", type = "int", default = CFG.r_param_start, min = 0, max = 9000 },
    { key = "default_force", label = "压辊压紧力 (N)", type = "number", default = CFG.default_force, min = 0.0, max = 5000.0, decimals = 1 },
    {
        key = "cut_mode",
        label = "切刀动作模式",
        type = "enum",
        default = CFG.cut_mode,
        options = { "hold_until_next_start", "pulse" },
    },
    { key = "cut_pulse_mm", label = "切刀脉冲行程 (mm)", type = "number", default = CFG.cut_pulse_mm, min = 0.5, max = 200.0, decimals = 2 },
    { key = "clamp_start_offset_mm", label = "夹持松开偏置 (mm)", type = "number", default = CFG.clamp_start_offset_mm, min = -50.0, max = 50.0, decimals = 2 },
    { key = "clamp_cut_offset_mm", label = "夹持夹紧偏置 (mm)", type = "number", default = CFG.clamp_cut_offset_mm, min = -50.0, max = 50.0, decimals = 2 },
    { key = "enable_trace", label = "启用 XOUT 追踪日志 (Trace)", type = "bool", default = CFG.enable_trace },
})
if user_params == nil then
    return nil
end

CFG.output_mode = user_params.output_mode
CFG.wpd_dir = user_params.wpd_dir
CFG.r_param_start = math.floor(user_params.r_param_start)
CFG.default_force = user_params.default_force
CFG.cut_mode = user_params.cut_mode
CFG.cut_pulse_mm = user_params.cut_pulse_mm
CFG.clamp_start_offset_mm = user_params.clamp_start_offset_mm
CFG.clamp_cut_offset_mm = user_params.clamp_cut_offset_mm
CFG.enable_trace = user_params.enable_trace

-- ============================================================================
-- Helpers
-- ============================================================================
local function sanitize_nc_name(name)
    if not name or name == "" then
        return "FiberArtProg"
    end
    local s = name:gsub("[^%w_]", "_")
    if s:match("^%d") then
        s = "P_" .. s
    end
    return s
end

local function fmt3(v)
    v = v or 0.0
    if math.abs(v) < 0.0005 then
        v = 0.0
    end
    return string.format("%.3f", v)
end

local function deg(rad)
    return (rad or 0.0) * (180.0 / math.pi)
end

local function get_dofs(wp)
    local d = wp.dofs
    if type(d) == "table" and #d == 3 then
        return d[1], d[2], d[3]
    end
    return 0, 6, 0
end

local function get_num_tows(waypoints)
    for i = 1, #waypoints do
        local reg = waypoints[i].registers
        if type(reg) == "table" and type(reg.ply_params) == "table" then
            local head = reg.ply_params.head
            if type(head) == "table" and type(head.num_tows_of_placement_head) == "number" then
                local n = math.floor(head.num_tows_of_placement_head)
                if n > 0 then
                    return n
                end
            end
        end
    end
    return CFG.default_num_tows
end

local function format_joint_line(joints, tdof, rdof, pdof, feed_mm)
    local parts = {}
    for i = 1, rdof do
        local axis_name = CFG.robot_axes[i] or ("A_" .. tostring(i))
        parts[#parts + 1] = string.format("%s=%s", axis_name, fmt3(deg(joints[tdof + i])))
    end
    if tdof > 0 then
        parts[#parts + 1] = string.format("%s=%s", CFG.track_axis, fmt3((joints[1] or 0.0) * 1000.0))
    end
    if pdof > 0 then
        parts[#parts + 1] = string.format("%s=%s", CFG.positioner_axis, fmt3(deg(joints[tdof + rdof + 1])))
    end
    parts[#parts + 1] = string.format("%s=%s", CFG.feed_axis, fmt3(feed_mm))
    return table.concat(parts, " ")
end

local function format_cartesian_line(wp, feed_mm)
    local pose = wp.pose
    if type(pose) ~= "table" or #pose < 7 then
        error("Waypoint is missing valid 7-element pose for Cartesian motion")
    end
    local x = pose[1] * 1000.0
    local y = pose[2] * 1000.0
    local z = pose[3] * 1000.0
    local abc = fa.quat_to_euler({ pose[4], pose[5], pose[6], pose[7] }, CFG.euler_seq, true)

    local parts = {
        string.format("X=%s", fmt3(x)),
        string.format("Y=%s", fmt3(y)),
        string.format("Z=%s", fmt3(z)),
        string.format("A=%s", fmt3(abc[1])),
        string.format("B=%s", fmt3(abc[2])),
        string.format("C=%s", fmt3(abc[3])),
    }

    local tdof, rdof, pdof = get_dofs(wp)
    local joints = wp.joints
    if type(joints) == "table" then
        if tdof > 0 then
            parts[#parts + 1] = string.format("%s=%s", CFG.track_axis, fmt3((joints[1] or 0.0) * 1000.0))
        end
        if pdof > 0 then
            parts[#parts + 1] = string.format("%s=%s", CFG.positioner_axis, fmt3(deg(joints[tdof + rdof + 1])))
        end
    end
    parts[#parts + 1] = string.format("%s=%s", CFG.feed_axis, fmt3(feed_mm))
    return table.concat(parts, " ")
end

local function is_layup_label(label)
    return label == "ContactPoint"
        or label == "HeatOnPoint"
        or label == "RestartPoint"
        or label == "PlyStartBoundaryPoint"
        or label == "LayupPoint"
        or label == "CutPoint"
        or label == "PlyEndBoundaryPoint"
        or label == "HeatOffPoint"
        or label == "DetachPoint"
end

-- ============================================================================
-- Pass 1: Split waypoints into plies & tapes, compute FEED axis & XOUT tables
-- ============================================================================
local waypoints = traj_data.waypoints
if type(waypoints) ~= "table" or #waypoints == 0 then
    error("traj_data.waypoints is empty; cannot generate Siemens XOUT program")
end

local prog_name = sanitize_nc_name(traj_data.name)
local xout_spf_base = prog_name .. "_XOUT"

-- Group waypoints into plies by TrajectoryStart / trajectory_index
local plies = {}
do
    local current_ply = nil
    local last_traj_idx = nil
    for i = 1, #waypoints do
        local wp = waypoints[i]
        local reg = wp.registers or {}
        local traj_idx = reg.trajectory_index
        local start_new = (current_ply == nil)
            or (reg.TrajectoryStart == true)
            or (traj_idx ~= nil and last_traj_idx ~= nil and traj_idx ~= last_traj_idx)
        if start_new then
            current_ply = {
                index = #plies + 1,
                name = reg.trajectory_name or ("Ply" .. tostring(#plies + 1)),
                waypoints = {},
            }
            plies[#plies + 1] = current_ply
        end
        current_ply.waypoints[#current_ply.waypoints + 1] = wp
        last_traj_idx = traj_idx
    end
end

local function split_ply_into_tapes(ply_wps)
    local tapes = {}
    local current_tape = nil
    local last_course_uuid = nil

    for i = 1, #ply_wps do
        local wp = ply_wps[i]
        local reg = wp.registers or {}
        local label = reg.label or ""
        local uuid = reg.course_uuid

        local start_new = false
        if current_tape == nil then
            start_new = true
        elseif uuid ~= nil and last_course_uuid ~= nil and uuid ~= last_course_uuid then
            start_new = true
        elseif label == "ApproachPoint" and current_tape.has_layup then
            start_new = true
        end

        if start_new then
            current_tape = {
                index = #tapes + 1,
                course_uuid = uuid,
                waypoints = {},
                has_layup = false,
            }
            tapes[#tapes + 1] = current_tape
        end

        if is_layup_label(label) then
            current_tape.has_layup = true
        end
        current_tape.waypoints[#current_tape.waypoints + 1] = wp
        if uuid ~= nil then
            last_course_uuid = uuid
        end
    end

    return tapes
end

local function push_strictly_increasing(list, value, signal_name)
    if #list > 0 and value <= list[#list] then
        value = list[#list] + CFG.min_switch_delta_mm
    end
    list[#list + 1] = value
end

local function build_ply_data(ply)
    local num_tows = get_num_tows(ply.waypoints)
    local tapes = split_ply_into_tapes(ply.waypoints)

    local fibers = {}
    for f = 1, num_tows do
        fibers[f] = { start = {}, cut = {}, clamp = {} }
    end

    local feed_mm = 0.0
    for t_idx = 1, #tapes do
        local tape = tapes[t_idx]
        tape.start_feed_mm = feed_mm
        tape.wp_feeds = {}

        local in_contact = false
        local has_contact_marker = false
        for i = 1, #tape.waypoints do
            local label = (tape.waypoints[i].registers or {}).label
            if label == "ContactPoint" then
                has_contact_marker = true
                break
            end
        end

        -- Per-fiber active segment state within this tape (supports multiple
        -- restart/cut cycles per tow within a single tape, e.g. over cutouts)
        local active_seg = {}
        local function flush_fiber_segment(f, ev)
            local off = CFG.fiber_offsets[f] or {}
            local start_on = ev.start_on + (off.start or 0.0)
            local start_off = (ev.start_off or (ev.start_on + 50.0)) + (off.start or 0.0)
            local cut_on = ev.cut_on + (off.cut or 0.0)
            local clamp_off = start_on + CFG.clamp_start_offset_mm + (off.clamp or 0.0)
            local clamp_on = cut_on + CFG.clamp_cut_offset_mm + (off.clamp or 0.0)

            -- Start (Feed) ON -> OFF
            push_strictly_increasing(fibers[f].start, start_on, "Start")
            push_strictly_increasing(fibers[f].start, start_off, "Start")

            -- Cut toggle pair
            if CFG.cut_mode == "pulse" then
                push_strictly_increasing(fibers[f].cut, cut_on, "Cut")
                push_strictly_increasing(fibers[f].cut, cut_on + CFG.cut_pulse_mm, "Cut")
            else
                -- Default "hold_until_next_start": open at Start, close at Cut
                push_strictly_increasing(fibers[f].cut, start_on, "Cut")
                push_strictly_increasing(fibers[f].cut, cut_on, "Cut")
            end

            -- Clamp release -> engage
            push_strictly_increasing(fibers[f].clamp, clamp_off, "Clamp")
            push_strictly_increasing(fibers[f].clamp, clamp_on, "Clamp")
        end

        local prev_layup_pose = nil
        for i = 1, #tape.waypoints do
            local wp = tape.waypoints[i]
            local reg = wp.registers or {}
            local label = reg.label or ""

            if label == "ContactPoint" then
                in_contact = true
                prev_layup_pose = wp.pose
            elseif not has_contact_marker and is_layup_label(label) and not in_contact then
                in_contact = true
                prev_layup_pose = wp.pose
            elseif in_contact and type(wp.pose) == "table" and type(prev_layup_pose) == "table" then
                local step_mm = fa.norm3(prev_layup_pose, wp.pose) * 1000.0
                if step_mm > 0.0 then
                    feed_mm = feed_mm + step_mm
                end
                prev_layup_pose = wp.pose
            end

            tape.wp_feeds[i] = feed_mm

            local ch = reg.channels
            if ch == nil or ch == 0 then
                ch = reg.restart_bits or 0
            end

            if label == "RestartPoint" then
                for f = 1, num_tows do
                    if fa.bit_test(ch, f - 1) then
                        active_seg[f] = {
                            start_on = feed_mm,
                            start_off = nil,
                            cut_on = nil,
                        }
                    end
                end
            elseif label == "PlyStartBoundaryPoint" then
                for f = 1, num_tows do
                    if fa.bit_test(ch, f - 1) and active_seg[f] ~= nil then
                        active_seg[f].start_off = feed_mm
                    end
                end
            elseif label == "CutPoint" then
                for f = 1, num_tows do
                    if fa.bit_test(ch, f - 1) and active_seg[f] ~= nil then
                        active_seg[f].cut_on = feed_mm
                        flush_fiber_segment(f, active_seg[f])
                        active_seg[f] = nil
                    end
                end
            end

            if label == "DetachPoint" then
                in_contact = false
                prev_layup_pose = nil
            end
        end

        tape.end_feed_mm = feed_mm
    end

    -- Allocate non-overlapping R-parameter ranges & validate CCXOUT limits
    local r_cursor = CFG.r_param_start
    local total_switches = 0
    local r_alloc = {}

    for f = 1, num_tows do
        local start_tbl = fibers[f].start
        local cut_tbl = fibers[f].cut
        local clamp_tbl = fibers[f].clamp

        local a = {
            idx_start = r_cursor,
            nb_start = #start_tbl,
        }
        r_cursor = r_cursor + #start_tbl
        a.idx_cut = r_cursor
        a.nb_cut = #cut_tbl
        r_cursor = r_cursor + #cut_tbl
        a.idx_clamp = r_cursor
        a.nb_clamp = #clamp_tbl
        r_cursor = r_cursor + #clamp_tbl

        total_switches = total_switches + #start_tbl + #cut_tbl + #clamp_tbl
        r_alloc[f] = a
    end

    if total_switches > CFG.max_total_switches then
        error(string.format(
            "Ply %d has %d XOUT switch positions, exceeding CCXOUT limit (%d)",
            ply.index, total_switches, CFG.max_total_switches))
    end
    if (r_cursor - 1) > CFG.max_r_param then
        error(string.format(
            "Ply %d requires R[%d], exceeding configured max_r_param (%d)",
            ply.index, r_cursor - 1, CFG.max_r_param))
    end

    ply.num_tows = num_tows
    ply.tapes = tapes
    ply.fibers = fibers
    ply.r_alloc = r_alloc
    ply.total_switches = total_switches
    return ply
end

for i = 1, #plies do
    build_ply_data(plies[i])
end

-- Resolve parking joint positions (prefer home_positions.joints)
local function resolve_parking_joints(first_wp)
    if type(traj_data.home_positions) == "table"
        and type(traj_data.home_positions.joints) == "table"
        and #traj_data.home_positions.joints > 0
    then
        return traj_data.home_positions.joints
    end
    if type(first_wp.joints) == "table" and #first_wp.joints > 0 then
        return first_wp.joints
    end
    return { 0, 0, 0, 0, 0, 0 }
end

-- ============================================================================
-- Pass 2: Emit single-file (.mpf) or multi-file (Main.mpf + PlyK.spf + XOUT)
-- ============================================================================
local function append_ply_xout_table(lines, ply)
    lines[#lines + 1] = string.format("PRESETON(%s,0)", CFG.feed_axis)
    lines[#lines + 1] = ""

    for f = 1, ply.num_tows do
        local a = ply.r_alloc[f]
        local tag = string.format("F%02d", f)
        lines[#lines + 1] = string.format("IdxStart%s=%d", tag, a.idx_start)
        lines[#lines + 1] = string.format("NbStart%s=%d", tag, a.nb_start)
        lines[#lines + 1] = string.format("IdxCut%s=%d", tag, a.idx_cut)
        lines[#lines + 1] = string.format("NbCut%s=%d", tag, a.nb_cut)
        lines[#lines + 1] = string.format("IdxClamp%s=%d", tag, a.idx_clamp)
        lines[#lines + 1] = string.format("NbClamp%s=%d", tag, a.nb_clamp)
    end

    for f = 1, ply.num_tows do
        local a = ply.r_alloc[f]
        local fib = ply.fibers[f]
        for j = 1, #fib.start do
            lines[#lines + 1] = string.format("R[%d]=%s", a.idx_start + j - 1, fmt3(fib.start[j]))
        end
        for j = 1, #fib.cut do
            lines[#lines + 1] = string.format("R[%d]=%s", a.idx_cut + j - 1, fmt3(fib.cut[j]))
        end
        for j = 1, #fib.clamp do
            lines[#lines + 1] = string.format("R[%d]=%s", a.idx_clamp + j - 1, fmt3(fib.clamp[j]))
        end
    end
end

local function append_ply_motion(lines, ply, p_idx, is_subprogram)
    local first_wp = ply.waypoints[1]
    local tdof, rdof, pdof = get_dofs(first_wp)
    local parking_joints = resolve_parking_joints(first_wp)
    -- In single-file mode, prefix tape labels with P<ply>_ to avoid collisions across plies.
    local label_prefix = is_subprogram and "N" or string.format("P%d_N", p_idx)
    local label_colon = is_subprogram and "" or ":"

    lines[#lines + 1] = "G500"
    lines[#lines + 1] = "TRAFOOF"
    lines[#lines + 1] = string.format("G1F%d", CFG.parking_feed_mm_min)
    lines[#lines + 1] = format_joint_line(parking_joints, tdof, rdof, pdof, 0.0)
    lines[#lines + 1] = "TRAORI"
    lines[#lines + 1] = "G54"
    lines[#lines + 1] = ""
    lines[#lines + 1] = string.format('GOTOF "%s"<<TAPE_NO', label_prefix)
    lines[#lines + 1] = ""

    for t_idx = 1, #ply.tapes do
        local tape = ply.tapes[t_idx]
        local start_feed = tape.start_feed_mm
        local end_feed = tape.end_feed_mm
        local first_tape_wp = tape.waypoints[1]
        local tape_entry_label = string.format("%s%d", label_prefix, t_idx)
        local tape_run_label = string.format("%s%d0000", label_prefix, t_idx)

        -- For tape >= 2, emit LinkPath from previous tape then jump to tape_run_label
        if t_idx > 1 then
            lines[#lines + 1] = string.format(";Tape%d******************************************************", t_idx)
            lines[#lines + 1] = string.format("FORCE = %.1f", CFG.default_force)
            lines[#lines + 1] = string.format(";LinkPath%d****************************************************", t_idx)
            lines[#lines + 1] = "WHEN TRUE DO TAPE_STEP=1"
            lines[#lines + 1] = string.format("G1F%d", CFG.rapid_feed_mm_min)
            if type(first_tape_wp.pose) == "table" then
                lines[#lines + 1] = format_cartesian_line(first_tape_wp, start_feed)
            end
            lines[#lines + 1] = ""
            lines[#lines + 1] = string.format("GOTOF %s", tape_run_label)
            lines[#lines + 1] = ""

            -- Mid-ply resume entry (wind-forward CCXOUT to start_feed)
            lines[#lines + 1] = tape_entry_label .. label_colon
            lines[#lines + 1] = "G500"
            lines[#lines + 1] = "TRAFOOF"
            lines[#lines + 1] = string.format("PRESETON(%s,%s)", CFG.feed_axis, fmt3(start_feed))
            lines[#lines + 1] = "TRAORI"
            lines[#lines + 1] = "G4 F0.1"
            lines[#lines + 1] = "when TRUE do XOUT_SKIP_POS"
            lines[#lines + 1] = "G4 F0"
            lines[#lines + 1] = "whenever XOUT_IS_SKIPPING do RDISABLE"
            lines[#lines + 1] = "G4 F0"
            lines[#lines + 1] = string.format("G1F%d", CFG.rapid_feed_mm_min)
            lines[#lines + 1] = "WHEN TRUE DO TAPE_STEP=1"
            lines[#lines + 1] = ""
        else
            lines[#lines + 1] = ";Tape1******************************************************"
            lines[#lines + 1] = tape_entry_label .. label_colon
            lines[#lines + 1] = string.format("FORCE = %.1f", CFG.default_force)
            lines[#lines + 1] = "WHEN TRUE DO TAPE_STEP=1"
            lines[#lines + 1] = ""
        end

        -- FromParking block
        lines[#lines + 1] = string.format(";FromParking%d****************************************************", t_idx)
        lines[#lines + 1] = "G500"
        lines[#lines + 1] = "TRAFOOF"
        lines[#lines + 1] = string.format("G1F%d", CFG.rapid_feed_mm_min)
        lines[#lines + 1] = format_joint_line(parking_joints, tdof, rdof, pdof, start_feed)
        if type(first_tape_wp.joints) == "table" and #first_tape_wp.joints >= (tdof + rdof + pdof) then
            lines[#lines + 1] = format_joint_line(first_tape_wp.joints, tdof, rdof, pdof, start_feed)
        end
        lines[#lines + 1] = "TRAORI"
        lines[#lines + 1] = "G54"
        lines[#lines + 1] = ""

        -- Main tape motion block
        lines[#lines + 1] = string.format(";Tape%d****************************************************", t_idx)
        lines[#lines + 1] = tape_run_label .. label_colon
        lines[#lines + 1] = "MTI_StartTape"
        lines[#lines + 1] = ""

        local last_f = nil
        local in_traori = true
        for i = 1, #tape.waypoints do
            local wp = tape.waypoints[i]
            local reg = wp.registers or {}
            local label = reg.label or ""
            local wp_feed = tape.wp_feeds[i]

            if label == "HeatOnPoint" then
                lines[#lines + 1] = "MTI_HEAT_ON"
            end

            local desired_f = nil
            if type(wp.speed) == "number" and wp.speed > 0.0 then
                desired_f = math.floor(wp.speed * 60000.0 + 0.5)
            elseif label == "ApproachPoint" or label == "DetachPoint" then
                desired_f = CFG.approach_feed_mm_min
            else
                desired_f = CFG.default_layup_feed_mm_min
            end

            if wp.motion_type == "MoveJ" and type(wp.joints) == "table" then
                if in_traori then
                    lines[#lines + 1] = "G500"
                    lines[#lines + 1] = "TRAFOOF"
                    in_traori = false
                end
                if desired_f ~= last_f then
                    lines[#lines + 1] = string.format("G1F%d", desired_f)
                    last_f = desired_f
                end
                local wt, wr, wp_dof = get_dofs(wp)
                lines[#lines + 1] = format_joint_line(wp.joints, wt, wr, wp_dof, wp_feed)
            else
                if not in_traori then
                    lines[#lines + 1] = "TRAORI"
                    lines[#lines + 1] = "G54"
                    in_traori = true
                end
                if desired_f ~= last_f then
                    lines[#lines + 1] = string.format("G1F%d", desired_f)
                    last_f = desired_f
                end
                lines[#lines + 1] = format_cartesian_line(wp, wp_feed)
            end

            if label == "ContactPoint" then
                lines[#lines + 1] = "WHEN TRUE DO TAPE_STEP=2 CAM_LIGHT_ON=1"
            elseif label == "DetachPoint" then
                lines[#lines + 1] = "WHEN TRUE DO TAPE_STEP=3 CAM_LIGHT_ON=0"
            elseif label == "HeatOffPoint" then
                lines[#lines + 1] = "MTI_HEAT_OFF"
            end
        end

        if not in_traori then
            lines[#lines + 1] = "TRAORI"
            lines[#lines + 1] = "G54"
        end

        lines[#lines + 1] = string.format("WHEN TRUE DO TAPE_NO = %d $AA_TOFF[Z]=0", t_idx + 1)
        lines[#lines + 1] = string.format("WHEN TRUE DO GO_CodeIP=%d", t_idx + 1)
        lines[#lines + 1] = ""

        -- ToParking block
        lines[#lines + 1] = string.format(";ToParking%d****************************************************", t_idx)
        lines[#lines + 1] = "STOPRE"
        if t_idx < #ply.tapes then
            lines[#lines + 1] = "IF DI_PauseTape==1"
            lines[#lines + 1] = "DO_GoParking=1"
            lines[#lines + 1] = "G500"
            lines[#lines + 1] = "TRAFOOF"
            lines[#lines + 1] = string.format("G1F%d", CFG.rapid_feed_mm_min)
            lines[#lines + 1] = format_joint_line(parking_joints, tdof, rdof, pdof, end_feed)
            lines[#lines + 1] = "TRAORI"
            lines[#lines + 1] = "G54"
            lines[#lines + 1] = "STOPRE"
            lines[#lines + 1] = "DO_EndToParking=1"
            lines[#lines + 1] = "DO_GoParking=0"
            lines[#lines + 1] = "STOPRE"
            lines[#lines + 1] = "ResetPrg"
            lines[#lines + 1] = "STOPRE"
            lines[#lines + 1] = "ENDIF"
            lines[#lines + 1] = ""
        else
            lines[#lines + 1] = "G500"
            lines[#lines + 1] = "TRAFOOF"
            lines[#lines + 1] = string.format("G1F%d", CFG.rapid_feed_mm_min)
            lines[#lines + 1] = format_joint_line(parking_joints, tdof, rdof, pdof, end_feed)
            lines[#lines + 1] = "STOPRE"
            lines[#lines + 1] = "MTIEndPly"
            lines[#lines + 1] = ""
            if is_subprogram then
                lines[#lines + 1] = "M17"
                lines[#lines + 1] = ""
            end
        end
    end
end

local trace_line = CFG.enable_trace
    and '$MN_XOUT_TRACE_FILE_NAME="Ply"<<PLY_NO<<_TRACE'
    or ';$MN_XOUT_TRACE_FILE_NAME="Ply"<<PLY_NO<<_TRACE'

if CFG.output_mode == "single_file" then
    local lines = {
        ";Main Program File (Single-File CCXOUT Mode)",
        "",
        string.format("; ********** FiberArt %s **********", version),
        string.format("; Program name : %s", prog_name),
        string.format("; Program creation date : %s", now),
        "; *****************************************",
        "",
        trace_line,
        "MTI_MACH_INI(1,0)",
        "",
        'GOTOF "PLY"<<PLY_NO',
        "",
    }

    for p_idx = 1, #plies do
        local ply = plies[p_idx]
        lines[#lines + 1] = string.format(";========== Ply %d (%s) ==========", p_idx, ply.name)
        lines[#lines + 1] = string.format("PLY%d:", p_idx)
        lines[#lines + 1] = ""
        append_ply_xout_table(lines, ply)
        lines[#lines + 1] = ""
        lines[#lines + 1] = "G500"
        lines[#lines + 1] = "TRAFOOF"
        lines[#lines + 1] = "NEWCONF"
        lines[#lines + 1] = "MTI_InitXout"
        lines[#lines + 1] = "TRAORI"
        lines[#lines + 1] = ""
        append_ply_motion(lines, ply, p_idx, false)
        if p_idx < #plies then
            lines[#lines + 1] = string.format("WHEN TRUE DO PLY_NO=%d", p_idx + 1)
            lines[#lines + 1] = ""
        end
    end

    lines[#lines + 1] = "MTI_EndProg"
    lines[#lines + 1] = ""
    lines[#lines + 1] = "M30"
    lines[#lines + 1] = ""
    return table.concat(lines, "\n")
end

-- Multi-file mode: Main.mpf + Ply1..N.spf + <prog_name>_XOUT.spf
local files = {}

-- 1) Main.mpf
do
    local lines = {
        ";Main Program File",
        "",
        string.format("; ********** FiberArt %s **********", version),
        string.format("; Program name : %s", prog_name),
        string.format("; Program creation date : %s", now),
        "; *****************************************",
        "",
        "MTI_MACH_INI(1,0)",
        "",
        'GOTOF "PLY"<<PLY_NO',
        "",
    }
    for i = 1, #plies do
        lines[#lines + 1] = string.format(";Ply %d (%s)", i, plies[i].name)
        lines[#lines + 1] = string.format("PLY%d:", i)
        lines[#lines + 1] = string.format('CALL "%s_N_Ply%d_SPF"', CFG.wpd_dir, i)
        if i < #plies then
            lines[#lines + 1] = string.format("WHEN TRUE DO PLY_NO=%d", i + 1)
        end
    end
    lines[#lines + 1] = "MTI_EndProg"
    lines[#lines + 1] = ""
    lines[#lines + 1] = "M30"
    lines[#lines + 1] = ""
    files["Main.mpf"] = table.concat(lines, "\n")
end

-- 2) <prog_name>_XOUT.spf
do
    local lines = {
        trace_line,
        "",
        'GOTOF "PLY"<<PLY_NO',
    }
    for p_idx = 1, #plies do
        lines[#lines + 1] = string.format("Ply%d:", p_idx)
        lines[#lines + 1] = ""
        append_ply_xout_table(lines, plies[p_idx])
        lines[#lines + 1] = ""
        lines[#lines + 1] = "GOTOF Fin"
        lines[#lines + 1] = ""
    end

    lines[#lines + 1] = "Fin:"
    lines[#lines + 1] = "G500"
    lines[#lines + 1] = "TRAFOOF"
    lines[#lines + 1] = "NEWCONF"
    lines[#lines + 1] = "MTI_InitXout"
    lines[#lines + 1] = "TRAORI"
    lines[#lines + 1] = "M17"
    lines[#lines + 1] = ""
    files[xout_spf_base .. ".spf"] = table.concat(lines, "\n")
end

-- 3) Ply1.spf ... PlyN.spf
for p_idx = 1, #plies do
    local lines = {
        string.format('CALL "%s_N_%s_SPF"', CFG.wpd_dir, xout_spf_base),
        "",
    }
    append_ply_motion(lines, plies[p_idx], p_idx, true)
    files[string.format("Ply%d.spf", p_idx)] = table.concat(lines, "\n")
end

return {
    main_file = "Main.mpf",
    subfolder = prog_name,
    files = files,
}
