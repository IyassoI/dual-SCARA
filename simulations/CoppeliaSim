-- Dual-Arm SCARA Battery Assembly & Spot-Welding Controller (for scara_dual_arm.ttt)
--   Phase 1 (Arm 1): Picks 3 vertical 50g 18650 batteries from Point A -> packs them at ~zero spacing at Point B (Arm 2 safely parked)
--   Phase 2 (Arm 1): Picks 7.6 cm metal busbar strip by ONE END -> places it flat on top of all 3 batteries and HOLDS IT STEADY!
--   Phase 3 (Arm 2): While Arm 1 holds the strip firmly in place, Arm 2 spot-welds Battery 1 -> Battery 2 -> Battery 3 with verified clearance -> retracts to park
--   Phase 4 (Arm 1): Releases the welded strip, lifts up, returns Home, and loops cleanly!

sim = require('sim')

-- =============================================================================
-- CONFIGURATION (Easy to tune!)
-- =============================================================================
local LOOP_CYCLE     = true   -- Continuously repeat the entire assembly + welding cycle
local SHOW_TIP_TRACE = true   -- Draw 3D cyan trajectory trail of Arm 1
local SMOOTH_MOTION  = true   -- Smooth S-curve acceleration/deceleration
local SPEED_SCALE    = 0.65   -- Slower, smooth industrial speed (lower = slower, 1.0 = faster)

-- Battery dimensions & mass (vertical 18650 cells):
local BAT_DIAMETER    = 0.018 -- 1.8 cm
local BAT_LENGTH      = 0.064 -- 6.4 cm
local BAT_MASS        = 0.050 -- 50 g

-- Metal strip dimensions (7.6 cm long so Arm 1 holds one end cleanly clear of Arm 2's welding head at Battery 3!):
local STRIP_THICKNESS = 0.001 -- 0.1 cm = 1.0 mm (set 0.0001 for 0.1 mm)
local STRIP_WIDTH     = 0.008 -- 0.8 cm
local STRIP_LENGTH    = 0.076 -- 7.6 cm (covers B1-B2-B3 + extended grab tab for collision-free simultaneous welding)
local STRIP_MASS      = 0.006 -- 6 g

-- Arm 1 heights & gripper angles:
local Z_START       =  0.000
local Z_UP          =  0.040
local Z_DOWN_BAT    = -0.146
local Z_PICK_STRIP  = -0.158
local Z_PLACE_STRIP = -0.1215

local GRIP_OPEN     =  0.00
local GRIP_BAT      = -0.85
local GRIP_STRIP    = -1.15

-- Arm 2 (Welder) heights & safe parked standby pose:
local ARM2_POS       = { -0.010, 0.425, 0.000 }
local ARM2_YAW_Z     = math.pi / 2.0
local Z_WELD_UP      =  0.045 -- Safe lifted standby Z
local Z_WELD_HOVER   = -0.082 -- Hover 3.5 cm above strip between welds
local Z_WELD_TIP_H   =  0.1820 -- Exact Z of Arm 2 copper electrode tips at home (qZ = 0)
local Z_WELD_CONTACT = (BAT_LENGTH + STRIP_THICKNESS) - Z_WELD_TIP_H -- -0.1170 m -> copper tips touch top of strip!
local ARM2_PARK_BASE  = -1.15 -- Parked rotated safely away while Arm 1 works
local ARM2_PARK_ELBOW = -0.90

-- Point A (3 batteries), Point B (packed row), Point C (metal strip holder):
local PICK_POINTS = {
    { -0.215,  0.040 },
    { -0.215,  0.000 },
    { -0.215, -0.040 },
}
local PLACE_CENTER       = { -0.010, 0.215 }
local PLACE_SPACING      = 0.0195
local STRIP_PICK_GRAB_XY = { -0.140, 0.155 }

-- Gear gains (same for both SCARA arms):
local GAIN_BASE_PINION = 5.0
local GAIN_ELBOW_GEAR  = 0.5
local GAIN_CLAW_JAW    = 0.02

-- Exact SCARA arm link geometry:
local L1             =  0.1250
local DX2_GRIP       = -0.1330 -- Arm 1 jaw center X relative to J_Elbow
local DX2_WELD       = -0.1270 -- Arm 2 copper welding rod center X relative to J_Elbow
local DY2_OPEN       =  0.0102
local DY2_BAT        =  0.0020
local DY2_STRIP      = -0.0012
local Z_JAW_TIP_HOME =  0.1860

-- =============================================================================
-- EXACT 2-LINK SCARA INVERSE KINEMATICS (Arm 1 & Arm 2)
-- =============================================================================
local function wrapPi(a)
    while a >  math.pi do a = a - 2.0 * math.pi end
    while a < -math.pi do a = a + 2.0 * math.pi end
    return a
end

local function solveIKLocal(lx, ly, dx2, dy2)
    local L2   = math.sqrt(dx2 * dx2 + dy2 * dy2)
    local phi2 = wrapPi(math.atan2(dy2, dx2) - math.pi)
    local r2   = lx * lx + ly * ly
    local c    = (r2 - L1 * L1 - L2 * L2) / (2.0 * L1 * L2)
    if c >  1.0 then c =  1.0 end
    if c < -1.0 then c = -1.0 end
    local beta   = -math.acos(c)
    local qElbow = wrapPi(beta - phi2)
    local a1     = math.atan2(ly, lx) - math.atan2(L2 * math.sin(beta), L1 + L2 * math.cos(beta))
    local qBase  = wrapPi(math.pi - a1)
    return qBase, qElbow
end

local function solveIK_Arm1(wx, wy, dy2)
    return solveIKLocal(wx, wy, DX2_GRIP, dy2)
end

local function solveIK_Arm2(wx, wy)
    local dx = wx - ARM2_POS[1]
    local dy = wy - ARM2_POS[2]
    local c, s = math.cos(-ARM2_YAW_Z), math.sin(-ARM2_YAW_Z)
    local lx = c * dx - s * dy
    local ly = s * dx + c * dy
    return solveIKLocal(lx, ly, DX2_WELD, 0.0)
end

-- Compute Point B tightly-packed battery slots + collision-free simultaneous hold/weld strip layout
local function computeLayout()
    local cx, cy = PLACE_CENTER[1], PLACE_CENTER[2]
    local bC, eC = solveIK_Arm1(cx, cy, DY2_BAT)
    local yawRow = math.pi - bC + eC
    local ux, uy = math.cos(yawRow), math.sin(yawRow)

    local placePts = {
        { cx + PLACE_SPACING * ux, cy + PLACE_SPACING * uy }, -- B1 (outermost, furthest from Arm 1)
        { cx,                      cy                      }, -- B2 (middle)
        { cx - PLACE_SPACING * ux, cy - PLACE_SPACING * uy }, -- B3 (innermost, closest to Arm 1)
    }

    -- Extended grab offset: Arm 1 holds the strip 26.5 mm behind B3's center (-46.0 mm from B2)!
    -- Clearance check at B3: Arm 1 gripper front edge is 10 mm forward (-36 mm), Arm 2 welder holder extends 11 mm (-30.5 mm)
    -- -> guaranteed 5.5 mm clean air gap between Arm 1 gripper and Arm 2 welder head even at the closest battery (B3)!
    local grabOffsetFromB2 = -(PLACE_SPACING + 0.0265) -- -0.0460 m along row axis
    local stripPlaceGrabXY = { cx + grabOffsetFromB2 * ux, cy + grabOffsetFromB2 * uy }

    local bSP, eSP = solveIK_Arm1(stripPlaceGrabXY[1], stripPlaceGrabXY[2], DY2_STRIP)
    local yawPlaceJaw = math.pi - bSP + eSP
    local stripLocalYawInJaw = wrapPi(yawRow - yawPlaceJaw)

    local bSC, eSC = solveIK_Arm1(STRIP_PICK_GRAB_XY[1], STRIP_PICK_GRAB_XY[2], DY2_STRIP)
    local yawPickJaw = math.pi - bSC + eSC
    local stripPickWorldYaw = wrapPi(yawPickJaw + stripLocalYawInJaw)

    -- Center of 7.6 cm strip sits +33.0 mm forward from Arm 1's grabbed end:
    --   from grab (-46 mm): back edge = -51 mm (5 mm past grab), front edge = +25 mm (covers B3, B2, B1 cleanly!)
    local stripCenterOffset = STRIP_LENGTH / 2.0 - 0.005 -- +0.0330 m forward along strip axis

    return {
        placePts          = placePts,
        yawRow            = yawRow,
        stripPlaceGrabXY  = stripPlaceGrabXY,
        stripPickWorldYaw = stripPickWorldYaw,
        stripLocalYaw     = stripLocalYawInJaw,
        stripCenterOffset = stripCenterOffset,
        bStripPick        = bSC,
        eStripPick        = eSC,
        bStripPlace       = bSP,
        eStripPlace       = eSP,
    }
end

local LAYOUT = computeLayout()
local PLACE_POINTS = LAYOUT.placePts

-- =============================================================================
-- UNIFIED DUAL-ARM TIMELINE (Arm 1 HOLDS strip steadily while Arm 2 welds!)
-- =============================================================================
local function buildSchedule()
    -- Waypoint: { t, b1, z1, e1, g1,  b2, z2, e2 }
    local wp = {}
    local batEvents = {}
    local weldEvents = {}
    local t = 0.0

    local b2Park, z2Park, e2Park = ARM2_PARK_BASE, Z_WELD_UP, ARM2_PARK_ELBOW

    local function addWP(dt, b1, z1, e1, g1, b2, z2, e2)
        t = t + dt
        table.insert(wp, { t = t, b1 = b1, z1 = z1, e1 = e1, g1 = g1, b2 = b2, z2 = z2, e2 = e2 })
    end

    table.insert(wp, { t = 0.0, b1 = 0.0, z1 = Z_START, e1 = 0.0, g1 = GRIP_OPEN, b2 = b2Park, z2 = z2Park, e2 = e2Park })

    -- -------------------------------------------------------------------------
    -- PHASE 1: Arm 1 picks & places all 3 vertical batteries (Arm 2 stays parked!)
    -- -------------------------------------------------------------------------
    for i = 1, #PICK_POINTS do
        local ax, ay = PICK_POINTS[i][1],  PICK_POINTS[i][2]
        local bx, by = PLACE_POINTS[i][1], PLACE_POINTS[i][2]

        local bA, eA = solveIK_Arm1(ax, ay, DY2_OPEN)
        local bB, eB = solveIK_Arm1(bx, by, DY2_BAT)

        addWP(2.8, bA, Z_UP,       eA, GRIP_OPEN, b2Park, z2Park, e2Park)
        addWP(2.8, bA, Z_DOWN_BAT, eA, GRIP_OPEN, b2Park, z2Park, e2Park)
        addWP(0.8, bA, Z_DOWN_BAT, eA, GRIP_OPEN, b2Park, z2Park, e2Park)
        local tCloseStart = t
        addWP(2.2, bA, Z_DOWN_BAT, eA, GRIP_BAT,  b2Park, z2Park, e2Park)
        local tCloseEnd = t
        addWP(1.0, bA, Z_DOWN_BAT, eA, GRIP_BAT,  b2Park, z2Park, e2Park)
        addWP(2.4, bA, Z_UP,       eA, GRIP_BAT,  b2Park, z2Park, e2Park)
        addWP(3.2, bB, Z_UP,       eB, GRIP_BAT,  b2Park, z2Park, e2Park)
        addWP(2.4, bB, Z_DOWN_BAT, eB, GRIP_BAT,  b2Park, z2Park, e2Park)
        local tOpenStart = t
        addWP(1.8, bB, Z_DOWN_BAT, eB, GRIP_OPEN, b2Park, z2Park, e2Park)
        addWP(0.6, bB, Z_DOWN_BAT, eB, GRIP_OPEN, b2Park, z2Park, e2Park)
        addWP(2.0, bB, Z_UP,       eB, GRIP_OPEN, b2Park, z2Park, e2Park)

        table.insert(batEvents, {
            batIdx      = i,
            tGraspStart = tCloseStart + 0.9,
            tGraspLock  = tCloseEnd,
            tRelease    = tOpenStart + 0.7,
        })
    end

    -- -------------------------------------------------------------------------
    -- PHASE 2: Arm 1 picks metal strip by ONE END and lowers it flat onto B1-B2-B3,
    --          then KEEPS HOLDING IT STEADY throughout Phase 3!
    -- -------------------------------------------------------------------------
    local bSPick,  eSPick  = LAYOUT.bStripPick,  LAYOUT.eStripPick
    local bSPlace, eSPlace = LAYOUT.bStripPlace, LAYOUT.eStripPlace

    addWP(3.0, bSPick,  Z_UP,          eSPick,  GRIP_OPEN,  b2Park, z2Park, e2Park)
    addWP(3.0, bSPick,  Z_PICK_STRIP,  eSPick,  GRIP_OPEN,  b2Park, z2Park, e2Park)
    addWP(0.8, bSPick,  Z_PICK_STRIP,  eSPick,  GRIP_OPEN,  b2Park, z2Park, e2Park)
    local tStripCloseStart = t
    addWP(2.4, bSPick,  Z_PICK_STRIP,  eSPick,  GRIP_STRIP, b2Park, z2Park, e2Park)
    local tStripCloseEnd = t
    addWP(1.0, bSPick,  Z_PICK_STRIP,  eSPick,  GRIP_STRIP, b2Park, z2Park, e2Park)
    addWP(2.6, bSPick,  Z_UP,          eSPick,  GRIP_STRIP, b2Park, z2Park, e2Park)
    addWP(3.4, bSPlace, Z_UP,          eSPlace, GRIP_STRIP, b2Park, z2Park, e2Park)
    addWP(3.0, bSPlace, Z_PLACE_STRIP, eSPlace, GRIP_STRIP, b2Park, z2Park, e2Park)
    -- Brief settle before Arm 2 approaches while Arm 1 holds the strip firmly in place!
    addWP(0.8, bSPlace, Z_PLACE_STRIP, eSPlace, GRIP_STRIP, b2Park, z2Park, e2Park)

    -- -------------------------------------------------------------------------
    -- PHASE 3: Arm 2 welds B1 -> B2 -> B3 while Arm 1 HOLDS the strip steady!
    -- -------------------------------------------------------------------------
    for i = 1, #PLACE_POINTS do
        local bx, by = PLACE_POINTS[i][1], PLACE_POINTS[i][2]
        local bW, eW = solveIK_Arm2(bx, by)

        if i == 1 then
            -- Arm 2 swings from parked pose above B1 (furthest from Arm 1)
            addWP(3.4, bSPlace, Z_PLACE_STRIP, eSPlace, GRIP_STRIP, bW, Z_WELD_UP,    eW)
            addWP(2.0, bSPlace, Z_PLACE_STRIP, eSPlace, GRIP_STRIP, bW, Z_WELD_HOVER, eW)
        else
            -- Short smooth hop to next battery
            addWP(1.6, bSPlace, Z_PLACE_STRIP, eSPlace, GRIP_STRIP, bW, Z_WELD_HOVER, eW)
        end

        -- Press copper electrodes cleanly onto the held metal strip over Battery i
        addWP(1.6, bSPlace, Z_PLACE_STRIP, eSPlace, GRIP_STRIP, bW, Z_WELD_CONTACT, eW)
        local tWeldStart = t
        -- Spot-weld discharge dwell (1.4 s)
        addWP(1.4, bSPlace, Z_PLACE_STRIP, eSPlace, GRIP_STRIP, bW, Z_WELD_CONTACT, eW)
        -- Lift electrodes cleanly back to hover
        addWP(1.4, bSPlace, Z_PLACE_STRIP, eSPlace, GRIP_STRIP, bW, Z_WELD_HOVER, eW)

        table.insert(weldEvents, {
            batIdx      = i,
            posXY       = { bx, by },
            tFlashStart = tWeldStart + 0.30,
            tFlashEnd   = tWeldStart + 1.00,
            tSpotDone   = tWeldStart + 0.75,
        })
    end

    -- Arm 2 lifts high and returns safely to park while Arm 1 STILL holds the welded strip
    local bLast, eLast = solveIK_Arm2(PLACE_POINTS[#PLACE_POINTS][1], PLACE_POINTS[#PLACE_POINTS][2])
    addWP(1.8, bSPlace, Z_PLACE_STRIP, eSPlace, GRIP_STRIP, bLast,  Z_WELD_UP, eLast)
    addWP(3.2, bSPlace, Z_PLACE_STRIP, eSPlace, GRIP_STRIP, b2Park, z2Park,    e2Park)

    -- -------------------------------------------------------------------------
    -- PHASE 4: Now that all 3 batteries are welded, Arm 1 releases the strip & returns Home!
    -- -------------------------------------------------------------------------
    local tStripOpenStart = t
    addWP(2.0, bSPlace, Z_PLACE_STRIP, eSPlace, GRIP_OPEN,  b2Park, z2Park, e2Park)
    addWP(0.8, bSPlace, Z_PLACE_STRIP, eSPlace, GRIP_OPEN,  b2Park, z2Park, e2Park)
    addWP(2.4, bSPlace, Z_UP,          eSPlace, GRIP_OPEN,  b2Park, z2Park, e2Park)
    addWP(3.2, 0.0,     Z_START,       0.0,     GRIP_OPEN,  b2Park, z2Park, e2Park)
    -- Pause 3.5 s to admire the finished spot-welded 3-cell battery pack!
    addWP(3.5, 0.0,     Z_START,       0.0,     GRIP_OPEN,  b2Park, z2Park, e2Park)

    local stripEvent = {
        tGraspStart = tStripCloseStart + 1.0,
        tGraspLock  = tStripCloseEnd,
        tRelease    = tStripOpenStart + 0.8,
    }

    return wp, batEvents, stripEvent, weldEvents, t
end

-- =============================================================================
-- HELPERS
-- =============================================================================
local function sampleSchedule(tCycle, wp)
    local function unpackWP(w) return w.b1, w.z1, w.e1, w.g1, w.b2, w.z2, w.e2 end
    if tCycle <= wp[1].t then return unpackWP(wp[1]) end
    local n = #wp
    if tCycle >= wp[n].t then return unpackWP(wp[n]) end
    for i = 1, n - 1 do
        local a, b = wp[i], wp[i + 1]
        if tCycle >= a.t and tCycle <= b.t then
            local alpha = (b.t > a.t) and ((tCycle - a.t) / (b.t - a.t)) or 1.0
            if SMOOTH_MOTION then alpha = 0.5 * (1.0 - math.cos(math.pi * alpha)) end
            return
                a.b1 + alpha * (b.b1 - a.b1),
                a.z1 + alpha * (b.z1 - a.z1),
                a.e1 + alpha * (b.e1 - a.e1),
                a.g1 + alpha * (b.g1 - a.g1),
                a.b2 + alpha * (b.b2 - a.b2),
                a.z2 + alpha * (b.z2 - a.z2),
                a.e2 + alpha * (b.e2 - a.e2)
        end
    end
    return unpackWP(wp[n])
end

local function setJointCmd(handle, value)
    if not handle or handle == -1 then return end
    local mode = sim.getJointMode(handle)
    if mode == sim.jointmode_dynamic then
        sim.setJointTargetPosition(handle, value)
    else
        sim.setJointPosition(handle, value)
    end
end

local function createVerticalBattery(name, pos, bodyColor)
    local bodyH = BAT_LENGTH - 0.002
    local body = sim.createPrimitiveShape(sim.primitiveshape_cylinder, { BAT_DIAMETER, BAT_DIAMETER, bodyH }, 0)
    sim.setObjectPosition(body, { 0.0, 0.0, 0.0 })
    sim.setShapeColor(body, nil, sim.colorcomponent_ambient_diffuse, bodyColor)
    sim.setShapeColor(body, nil, sim.colorcomponent_specular, { 0.45, 0.45, 0.45 })

    local ring = sim.createPrimitiveShape(sim.primitiveshape_cylinder, { BAT_DIAMETER * 0.97, BAT_DIAMETER * 0.97, 0.0015 }, 0)
    sim.setObjectPosition(ring, { 0.0, 0.0, bodyH / 2.0 - 0.0002 })
    sim.setShapeColor(ring, nil, sim.colorcomponent_ambient_diffuse, { 0.95, 0.95, 0.95 })

    local cap = sim.createPrimitiveShape(sim.primitiveshape_cylinder, { 0.007, 0.007, 0.002 }, 0)
    sim.setObjectPosition(cap, { 0.0, 0.0, bodyH / 2.0 + 0.001 })
    sim.setShapeColor(cap, nil, sim.colorcomponent_ambient_diffuse, { 0.85, 0.87, 0.90 })

    local bat = sim.groupShapes({ cap, ring, body }, false)
    sim.setObjectAlias(bat, name)
    sim.setShapeMass(bat, BAT_MASS)
    sim.setObjectPosition(bat, pos)
    sim.setObjectOrientation(bat, { 0.0, 0.0, 0.0 })
    sim.setObjectInt32Param(bat, sim.shapeintparam_static, 1)
    sim.setObjectInt32Param(bat, sim.shapeintparam_respondable, 0)
    return bat
end

local function createRowTray(name, p1, p3, color)
    local cx = 0.5 * (p1[1] + p3[1])
    local cy = 0.5 * (p1[2] + p3[2])
    local dx = p3[1] - p1[1]
    local dy = p3[2] - p1[2]
    local len = math.sqrt(dx * dx + dy * dy) + 0.026
    local yaw = math.atan2(dy, dx)
    local tray = sim.createPrimitiveShape(sim.primitiveshape_cuboid, { len, 0.026, 0.0015 }, 0)
    sim.setObjectAlias(tray, name)
    sim.setObjectPosition(tray, { cx, cy, 0.00075 })
    sim.setObjectOrientation(tray, { 0.0, 0.0, yaw })
    sim.setShapeColor(tray, nil, sim.colorcomponent_ambient_diffuse, color)
    sim.setObjectInt32Param(tray, sim.shapeintparam_static, 1)
    sim.setObjectInt32Param(tray, sim.shapeintparam_respondable, 0)
    return tray
end

local function createMetalStripAndHolder()
    local zStripPick = Z_JAW_TIP_HOME + Z_PICK_STRIP
    local yaw = LAYOUT.stripPickWorldYaw
    local ux, uy = math.cos(yaw), math.sin(yaw)
    local gx, gy = STRIP_PICK_GRAB_XY[1], STRIP_PICK_GRAB_XY[2]

    local sx = gx + LAYOUT.stripCenterOffset * ux
    local sy = gy + LAYOUT.stripCenterOffset * uy

    local strip = sim.createPrimitiveShape(sim.primitiveshape_cuboid, { STRIP_LENGTH, STRIP_WIDTH, STRIP_THICKNESS }, 0)
    sim.setObjectAlias(strip, 'Metal_Busbar_Strip')
    sim.setShapeMass(strip, STRIP_MASS)
    sim.setObjectPosition(strip, { sx, sy, zStripPick })
    sim.setObjectOrientation(strip, { 0.0, 0.0, yaw })
    sim.setShapeColor(strip, nil, sim.colorcomponent_ambient_diffuse, { 0.84, 0.87, 0.92 })
    sim.setShapeColor(strip, nil, sim.colorcomponent_specular, { 0.80, 0.80, 0.80 })
    sim.setObjectInt32Param(strip, sim.shapeintparam_static, 1)
    sim.setObjectInt32Param(strip, sim.shapeintparam_respondable, 0)

    local standH = zStripPick - STRIP_THICKNESS / 2.0
    local standOffset = LAYOUT.stripCenterOffset + 0.015
    local stand = sim.createPrimitiveShape(sim.primitiveshape_cuboid, { 0.044, 0.022, standH }, 0)
    sim.setObjectAlias(stand, 'Strip_Ground_Holder')
    sim.setObjectPosition(stand, { gx + standOffset * ux, gy + standOffset * uy, standH / 2.0 })
    sim.setObjectOrientation(stand, { 0.0, 0.0, yaw })
    sim.setShapeColor(stand, nil, sim.colorcomponent_ambient_diffuse, { 0.28, 0.32, 0.38 })
    sim.setObjectInt32Param(stand, sim.shapeintparam_static, 1)
    sim.setObjectInt32Param(stand, sim.shapeintparam_respondable, 0)

    return strip, stand
end

-- =============================================================================
-- COPPELIASIM CALLBACKS
-- =============================================================================
function sysCall_init()
    -- Arm 1 (SCARA_Robot - Pick & Place with Gripper)
    j1Base      = sim.getObject('../J_Base')
    j1Pinion    = sim.getObject('../J_Pinion')
    j1ZLift     = sim.getObject('../J_Base/J_ZLift')
    j1Elbow     = sim.getObject('../J_Base/J_ZLift/J_Elbow')
    j1ElbowGear = sim.getObject('../J_Base/J_ZLift/J_ElbowGear')
    j1GripGear  = sim.getObject('../J_Base/J_ZLift/J_Elbow/J_GripGear')
    j1GripJaw   = sim.getObject('../J_Base/J_ZLift/J_Elbow/J_GripJaw')
    sim.setJointInterval(j1ZLift, false, { -0.17, 0.25 })

    -- Arm 2 (SCARA_Tool_Arm - Dual Copper Electrode Spot Welder)
    arm2Root = sim.getObject('/SCARA_Tool_Arm', { noError = true })
    if arm2Root == -1 then arm2Root = sim.getObject('/SCARA_Robot_2', { noError = true }) end
    if arm2Root ~= -1 then
        j2Base      = sim.getObject('/SCARA_Tool_Arm/J_Base',                     { noError = true })
        j2Pinion    = sim.getObject('/SCARA_Tool_Arm/J_Pinion',                   { noError = true })
        j2ZLift     = sim.getObject('/SCARA_Tool_Arm/J_Base/J_ZLift',             { noError = true })
        j2Elbow     = sim.getObject('/SCARA_Tool_Arm/J_Base/J_ZLift/J_Elbow',     { noError = true })
        j2ElbowGear = sim.getObject('/SCARA_Tool_Arm/J_Base/J_ZLift/J_ElbowGear', { noError = true })
        weldTipH    = sim.getObject('/SCARA_Tool_Arm/J_Base/J_ZLift/J_Elbow/Weld_Tip', { noError = true })
        if j2ZLift ~= -1 then sim.setJointInterval(j2ZLift, false, { -0.17, 0.25 }) end
        local p2 = sim.getObjectPosition(arm2Root)
        ARM2_POS = { p2[1], p2[2], p2[3] }
        local o2 = sim.getObjectOrientation(arm2Root)
        ARM2_YAW_Z = o2[3]
    end

    tipDummy = sim.getObject('../J_Base/J_ZLift/J_Elbow/Gripper_Tip', { noError = true })
    traceObj = -1
    if SHOW_TIP_TRACE and tipDummy ~= -1 then
        sim.setObjectInt32Param(tipDummy, sim.objintparam_visibility_layer, 0)
        traceObj = sim.addDrawingObject(sim.drawing_linestrip, 2.5, 0.0, -1, 5000, { 0.15, 0.75, 1.0 })
    end

    waypoints, batEvents, stripEvent, weldEvents, CYCLE_DURATION = buildSchedule()

    setJointCmd(j1Base, 0.0); setJointCmd(j1ZLift, 0.0); setJointCmd(j1Elbow, 0.0)
    setJointCmd(j1GripGear, 0.0); setJointCmd(j1GripJaw, 0.0)

    local batZ_floor = (BAT_LENGTH - 0.002) / 2.0
    createdObjects = {}

    gripAttach = sim.createDummy(0.005)
    sim.setObjectAlias(gripAttach, 'Vertical_Grip_Attach')
    sim.setObjectPosition(gripAttach, { -0.2580, DY2_BAT, batZ_floor - Z_DOWN_BAT })
    sim.setObjectOrientation(gripAttach, { 0.0, 0.0, 0.0 })
    sim.setObjectInt32Param(gripAttach, sim.objintparam_visibility_layer, 0)
    sim.setObjectParent(gripAttach, j1Elbow, true)
    table.insert(createdObjects, gripAttach)

    stripAttach = sim.createDummy(0.004)
    sim.setObjectAlias(stripAttach, 'Strip_End_Attach')
    local aStripHome = math.pi + LAYOUT.stripLocalYaw
    sim.setObjectPosition(stripAttach, {
        -0.2580 + LAYOUT.stripCenterOffset * math.cos(aStripHome),
        DY2_STRIP + LAYOUT.stripCenterOffset * math.sin(aStripHome),
        Z_JAW_TIP_HOME
    })
    sim.setObjectOrientation(stripAttach, { 0.0, 0.0, aStripHome })
    sim.setObjectInt32Param(stripAttach, sim.objintparam_visibility_layer, 0)
    sim.setObjectParent(stripAttach, j1Elbow, true)
    table.insert(createdObjects, stripAttach)

    local batColors = { { 0.12, 0.68, 0.32 }, { 0.16, 0.74, 0.38 }, { 0.10, 0.60, 0.28 } }
    batteries, batteryHomeMats, batteryStates = {}, {}, {}
    for i = 1, #PICK_POINTS do
        local bH = createVerticalBattery('Battery_18650_' .. i, { PICK_POINTS[i][1], PICK_POINTS[i][2], batZ_floor }, batColors[i])
        table.insert(createdObjects, bH)
        batteries[i] = bH
        batteryHomeMats[i] = sim.getObjectMatrix(bH)
        batteryStates[i] = 'at_A'
    end

    table.insert(createdObjects, createRowTray('Pick_Tray_A',  PICK_POINTS[1],  PICK_POINTS[#PICK_POINTS],   { 0.18, 0.72, 0.36 }))
    table.insert(createdObjects, createRowTray('Place_Tray_B', PLACE_POINTS[1], PLACE_POINTS[#PLACE_POINTS], { 0.92, 0.52, 0.14 }))

    stripH, stripStandH = createMetalStripAndHolder()
    table.insert(createdObjects, stripH)
    table.insert(createdObjects, stripStandH)
    stripHomeMat = sim.getObjectMatrix(stripH)
    stripState = 'at_holder'

    -- Glowing spot-weld spark flash
    sparkH = sim.createPrimitiveShape(sim.primitiveshape_spheroid, { 0.011, 0.011, 0.011 }, 0)
    sim.setObjectAlias(sparkH, 'Weld_Spark_Flash')
    sim.setShapeColor(sparkH, nil, sim.colorcomponent_ambient_diffuse, { 1.0, 0.85, 0.20 })
    sim.setShapeColor(sparkH, nil, sim.colorcomponent_emission, { 1.0, 0.72, 0.12 })
    sim.setObjectInt32Param(sparkH, sim.shapeintparam_static, 1)
    sim.setObjectInt32Param(sparkH, sim.shapeintparam_respondable, 0)
    sim.setObjectInt32Param(sparkH, sim.objintparam_visibility_layer, 0)
    table.insert(createdObjects, sparkH)

    -- 6 spot-weld nugget marks (2 per battery, revealed when Arm 2 welds each cell)
    weldMarks, weldDone = {}, {}
    local ux, uy = math.cos(LAYOUT.yawRow), math.sin(LAYOUT.yawRow)
    for i = 1, #PLACE_POINTS do
        weldMarks[i] = {}
        weldDone[i] = false
        local bx, by = PLACE_POINTS[i][1], PLACE_POINTS[i][2]
        for k, side in ipairs({ -1, 1 }) do
            local mk = sim.createPrimitiveShape(sim.primitiveshape_cylinder, { 0.0020, 0.0020, 0.0006 }, 0)
            sim.setObjectAlias(mk, string.format('Weld_Spot_%d_%d', i, k))
            sim.setObjectPosition(mk, { bx + side * 0.0022 * ux, by + side * 0.0022 * uy, BAT_LENGTH + STRIP_THICKNESS + 0.0003 })
            sim.setShapeColor(mk, nil, sim.colorcomponent_ambient_diffuse, { 0.22, 0.18, 0.16 })
            sim.setObjectInt32Param(mk, sim.shapeintparam_static, 1)
            sim.setObjectInt32Param(mk, sim.shapeintparam_respondable, 0)
            sim.setObjectInt32Param(mk, sim.objintparam_visibility_layer, 0)
            table.insert(createdObjects, mk)
            weldMarks[i][k] = mk
        end
    end

    lastCycleIdx = 0
    applyTrajectory(0.0)
end

local function updatePayloadsAndWelds(tCycle, cycleIdx)
    if not batteries then return end

    if LOOP_CYCLE and cycleIdx > lastCycleIdx then
        lastCycleIdx = cycleIdx
        for i = 1, #batteries do
            sim.setObjectParent(batteries[i], -1, true)
            sim.setObjectMatrix(batteries[i], batteryHomeMats[i])
            batteryStates[i] = 'at_A'
        end
        sim.setObjectParent(stripH, -1, true)
        sim.setObjectMatrix(stripH, stripHomeMat)
        stripState = 'at_holder'
        for i = 1, #weldMarks do
            weldDone[i] = false
            for k = 1, #weldMarks[i] do
                sim.setObjectInt32Param(weldMarks[i][k], sim.objintparam_visibility_layer, 0)
            end
        end
    end

    -- 1. Update 3 batteries
    for _, ev in ipairs(batEvents) do
        local i = ev.batIdx
        local bH = batteries[i]
        local st = batteryStates[i]
        if st == 'at_A' and tCycle >= ev.tGraspLock and tCycle < ev.tRelease then
            sim.setObjectParent(bH, gripAttach, true)
            sim.setObjectPosition(bH, gripAttach, { 0.0, 0.0, 0.0 })
            sim.setObjectOrientation(bH, gripAttach, { 0.0, 0.0, 0.0 })
            batteryStates[i] = 'gripped'
        elseif st == 'at_A' and tCycle >= ev.tGraspStart and tCycle < ev.tGraspLock then
            local alpha = (tCycle - ev.tGraspStart) / (ev.tGraspLock - ev.tGraspStart)
            if SMOOTH_MOTION then alpha = 0.5 * (1.0 - math.cos(math.pi * alpha)) end
            local pTarget = sim.getObjectPosition(gripAttach)
            local m0 = batteryHomeMats[i]
            sim.setObjectPosition(bH, { m0[4] + alpha * (pTarget[1] - m0[4]), m0[8] + alpha * (pTarget[2] - m0[8]), m0[12] })
        elseif st == 'gripped' and tCycle >= ev.tRelease then
            sim.setObjectParent(bH, -1, true)
            local p = sim.getObjectPosition(bH)
            sim.setObjectPosition(bH, { p[1], p[2], batteryHomeMats[i][12] })
            sim.setObjectOrientation(bH, { 0.0, 0.0, 0.0 })
            batteryStates[i] = 'at_B'
        end
    end

    -- 2. Update metal busbar strip (held continuously by Arm 1 throughout Phase 3 welding!)
    if stripState == 'at_holder' and tCycle >= stripEvent.tGraspLock and tCycle < stripEvent.tRelease then
        sim.setObjectParent(stripH, stripAttach, true)
        sim.setObjectPosition(stripH, stripAttach, { 0.0, 0.0, 0.0 })
        sim.setObjectOrientation(stripH, stripAttach, { 0.0, 0.0, 0.0 })
        stripState = 'gripped'
    elseif stripState == 'gripped' and tCycle >= stripEvent.tRelease then
        sim.setObjectParent(stripH, -1, true)
        local p = sim.getObjectPosition(stripH)
        sim.setObjectPosition(stripH, { p[1], p[2], BAT_LENGTH + STRIP_THICKNESS / 2.0 })
        sim.setObjectOrientation(stripH, { 0.0, 0.0, LAYOUT.yawRow })
        stripState = 'on_batteries'
    end

    -- 3. Update spot-weld spark flash & permanent weld nugget marks
    local flashActive = false
    for _, we in ipairs(weldEvents) do
        local i = we.batIdx
        if tCycle >= we.tFlashStart and tCycle <= we.tFlashEnd then
            flashActive = true
            sim.setObjectPosition(sparkH, { we.posXY[1], we.posXY[2], BAT_LENGTH + STRIP_THICKNESS + 0.002 })
            local flicker = (math.floor(tCycle * 30) % 2 == 0) and 1 or 0
            sim.setObjectInt32Param(sparkH, sim.objintparam_visibility_layer, flicker)
        end
        if not weldDone[i] and tCycle >= we.tSpotDone then
            weldDone[i] = true
            for k = 1, #weldMarks[i] do
                sim.setObjectInt32Param(weldMarks[i][k], sim.objintparam_visibility_layer, 1)
            end
        end
    end
    if not flashActive then
        sim.setObjectInt32Param(sparkH, sim.objintparam_visibility_layer, 0)
    end
end

function applyTrajectory(t)
    local tScaled = t * SPEED_SCALE
    local cycleIdx = 0
    local tCycle = tScaled
    if LOOP_CYCLE then
        cycleIdx = math.floor(tScaled / CYCLE_DURATION)
        tCycle = tScaled % CYCLE_DURATION
    end

    local b1, z1, e1, g1, b2, z2, e2 = sampleSchedule(tCycle, waypoints)

    -- Drive Arm 1 (SCARA_Robot)
    setJointCmd(j1Base,      b1)
    setJointCmd(j1Pinion,    GAIN_BASE_PINION * b1)
    setJointCmd(j1ZLift,     z1)
    setJointCmd(j1Elbow,     e1)
    setJointCmd(j1ElbowGear, GAIN_ELBOW_GEAR * e1)
    setJointCmd(j1GripGear,  g1)
    setJointCmd(j1GripJaw,   GAIN_CLAW_JAW * g1)

    -- Drive Arm 2 (SCARA_Tool_Arm - Welder)
    if j2Base and j2Base ~= -1 then
        setJointCmd(j2Base,      b2)
        setJointCmd(j2Pinion,    GAIN_BASE_PINION * b2)
        setJointCmd(j2ZLift,     z2)
        setJointCmd(j2Elbow,     e2)
        setJointCmd(j2ElbowGear, GAIN_ELBOW_GEAR * e2)
    end

    updatePayloadsAndWelds(tCycle, cycleIdx)
end

function sysCall_actuation()
    local t = sim.getSimulationTime()
    applyTrajectory(t)

    if traceObj ~= -1 and tipDummy ~= -1 then
        local p = sim.getObjectPosition(tipDummy)
        sim.addDrawingObjectItem(traceObj, p)
    end
end

function sysCall_cleanup()
    if traceObj and traceObj ~= -1 then sim.removeDrawingObject(traceObj) end
    if createdObjects then
        for _, h in ipairs(createdObjects) do
            if sim.isHandle(h) then sim.removeObjects({ h }) end
        end
    end
end
