#ifndef CALIB_SEQUENCES_H
#define CALIB_SEQUENCES_H

#include <Arduino.h>

// Auto-updated revision stamp — flashing a newly exported header overrides older NVS flash data
#define CALIB_HEADER_REVISION        1765302000UL
#define CALIB_DEFAULT_BATTERY_COUNT  2

// Verified Mechanical, CAD Gear (120:21) & DRV8825 1/16 Microstep Scale Constants
#define CALIB_BASE_GEAR_TEETH        120.0f
#define CALIB_BASE_PINION_TEETH      21.0f
#define CALIB_BASE_STEPS_PER_DEG     50.7937f
#define CALIB_BASE_MAX_DEG           270.0f
#define CALIB_Z_STEPS_PER_MM         400.0000f
#define CALIB_Z_MIN_MM               92.0f
#define CALIB_Z_MAX_MM               240.0f

// Default Direction & Signal Polarities (overridable live via Web Studio & saved to NVS)
#define CALIB_BASE_INVERT_DIR        false
#define CALIB_Z_INVERT_DIR           false
#define CALIB_ELBOW_INVERT           false
#define CALIB_GRIPPER_INVERT         false
#define CALIB_WELD_ACTIVE_HIGH       true

// Safe Retracted Dock Poses (arms folded & pointed away from each other)
#define DOCK_ARM1_BASE_DEG           0.0f
#define DOCK_ARM1_Z_MM               240.0f
#define DOCK_ARM1_ELBOW_DEG          15.0f
#define DOCK_ARM1_TOOL_DEG           40.0f

#define DOCK_ARM2_BASE_DEG           260.0f
#define DOCK_ARM2_Z_MM               240.0f
#define DOCK_ARM2_ELBOW_DEG          15.0f
#define DOCK_ARM2_TOOL_DEG           70.0f

// ESP-NOW Inter-Arm Step Synchronization Flags
enum StepSyncFlag : uint8_t {
    STEP_SYNC_NONE      = 0, // Broadcast STEP_REACHED flag on arrival & continue
    STEP_SYNC_WAIT_PEER = 1, // Hold at this pose until peer broadcasts HANDOFF_GO
    STEP_SYNC_SIGNAL_GO = 2, // Broadcast HANDOFF_GO after reaching this pose
    STEP_SYNC_SIG_WAIT  = 3  // Broadcast HANDOFF_GO, then wait for peer's HANDOFF_GO back
};

struct SequenceStep {
    float         baseDeg;
    float         zMm;       // Carriage height (92.0 - 240.0 mm, Top-Homed)
    float         elbowDeg;
    float         gripperDeg;
    unsigned long dwellMs;
    uint16_t      weldMs;    // 0 = no weld; 10..120 = fire spot weld pulse on arrival
    uint8_t       syncFlag;  // StepSyncFlag (ESP-NOW inter-arm turn handoff)
};

// Default 2-Battery Collision-Free Sequence (Arm 1: 26 steps -> clears & signals Arm 2)
const SequenceStep ARM1_CUSTOM_SEQ[] = {
    {   0.0f, 240.0f, 15.0f,  40.0f, 180, 0, STEP_SYNC_NONE },     // Step 1: Docked Start
    {   5.1f, 238.0f, 58.5f,  40.0f, 120, 0, STEP_SYNC_NONE },     // Step 2: Hover Battery 1
    {   5.1f, 110.0f, 58.5f,  40.0f, 120, 0, STEP_SYNC_NONE },     // Step 3: Lower to Cell 1
    {   5.1f, 110.0f, 58.5f, 122.0f, 200, 0, STEP_SYNC_NONE },     // Step 4: Grip Cell 1
    {   5.1f, 238.0f, 58.5f, 122.0f, 120, 0, STEP_SYNC_NONE },     // Step 5: Lift Cell 1
    { 109.8f, 238.0f, 28.0f, 122.0f, 140, 0, STEP_SYNC_NONE },     // Step 6: Hover Jig 1
    { 109.8f, 100.0f, 28.0f, 122.0f, 120, 0, STEP_SYNC_NONE },     // Step 7: Lower to Jig 1
    { 109.8f, 100.0f, 28.0f,  40.0f, 200, 0, STEP_SYNC_NONE },     // Step 8: Release Cell 1
    { 109.8f, 238.0f, 28.0f,  40.0f, 120, 0, STEP_SYNC_NONE },     // Step 9: Lift Clear 1
    {   9.2f, 238.0f, 39.1f,  40.0f, 120, 0, STEP_SYNC_NONE },     // Step 10: Hover Battery 2
    {   9.2f, 110.0f, 39.1f,  40.0f, 120, 0, STEP_SYNC_NONE },     // Step 11: Lower to Cell 2
    {   9.2f, 110.0f, 39.1f, 122.0f, 200, 0, STEP_SYNC_NONE },     // Step 12: Grip Cell 2
    {   9.2f, 238.0f, 39.1f, 122.0f, 120, 0, STEP_SYNC_NONE },     // Step 13: Lift Cell 2
    { 121.0f, 238.0f, 13.4f, 122.0f, 140, 0, STEP_SYNC_NONE },     // Step 14: Hover Jig 2
    { 121.0f, 100.0f, 13.4f, 122.0f, 120, 0, STEP_SYNC_NONE },     // Step 15: Lower to Jig 2
    { 121.0f, 100.0f, 13.4f,  40.0f, 200, 0, STEP_SYNC_NONE },     // Step 16: Release Cell 2
    { 121.0f, 238.0f, 13.4f,  40.0f, 120, 0, STEP_SYNC_NONE },     // Step 17: Lift Clear 2
    { 220.6f, 238.0f, 31.0f,  40.0f, 120, 0, STEP_SYNC_NONE },     // Step 18: Hover Nickel Strip
    { 220.6f, 146.1f, 31.0f,  40.0f, 120, 0, STEP_SYNC_NONE },     // Step 19: Lower to Nickel
    { 220.6f, 146.1f, 31.0f, 132.0f, 200, 0, STEP_SYNC_NONE },     // Step 20: Grip Nickel Strip
    { 220.6f, 238.0f, 31.0f, 132.0f, 120, 0, STEP_SYNC_NONE },     // Step 21: Lift Nickel Strip
    { 115.5f, 238.0f, 20.3f, 132.0f, 140, 0, STEP_SYNC_NONE },     // Step 22: Hover Jig Strip
    { 115.5f, 138.1f, 20.3f, 132.0f, 140, 0, STEP_SYNC_NONE },     // Step 23: Lower Strip to Jig
    { 115.5f, 138.1f, 20.3f,  40.0f, 200, 0, STEP_SYNC_NONE },     // Step 24: Release Strip
    { 115.5f, 238.0f, 20.3f,  40.0f, 120, 0, STEP_SYNC_NONE },     // Step 25: Lift Clear Strip
    {   0.0f, 240.0f, 15.0f,  40.0f, 250, 0, STEP_SYNC_SIG_WAIT }  // Step 26: Clear for Welder & Wait
};
const uint8_t ARM1_CUSTOM_SEQ_COUNT = sizeof(ARM1_CUSTOM_SEQ) / sizeof(ARM1_CUSTOM_SEQ[0]);

// Default 2-Battery Spot Weld Sequence (Arm 2: waits at Dock for Arm 1 -> welds -> signals done)
const SequenceStep ARM2_CUSTOM_SEQ[] = {
    { 260.0f, 240.0f,  15.0f, 70.0f, 200,  0, STEP_SYNC_WAIT_PEER }, // Step 1: Wait at Dock for Arm 1
    {  97.2f, 178.1f, 166.6f, 70.0f, 150,  0, STEP_SYNC_NONE },      // Step 2: Hover Spot 1
    {  97.2f, 140.1f, 166.6f, 90.0f, 450, 60, STEP_SYNC_NONE },      // Step 3: Descend & Weld 1
    {  97.2f, 178.1f, 166.6f, 70.0f, 150,  0, STEP_SYNC_NONE },      // Step 4: Lift Clear 1
    {  90.9f, 178.1f, 166.6f, 70.0f, 150,  0, STEP_SYNC_NONE },      // Step 5: Hover Spot 2
    {  90.9f, 140.1f, 166.6f, 90.0f, 450, 60, STEP_SYNC_NONE },      // Step 6: Descend & Weld 2
    {  90.9f, 240.0f, 166.6f, 70.0f, 150,  0, STEP_SYNC_NONE },      // Step 7: Lift Top
    { 260.0f, 240.0f,  15.0f, 70.0f, 250,  0, STEP_SYNC_SIGNAL_GO }  // Step 8: Retract & Signal Done
};
const uint8_t ARM2_CUSTOM_SEQ_COUNT = sizeof(ARM2_CUSTOM_SEQ) / sizeof(ARM2_CUSTOM_SEQ[0]);

#endif // CALIB_SEQUENCES_H
