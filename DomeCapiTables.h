//-----------------------------------------------------------------------------------------------
// DomeCapiTables — the dome's servos and commands as the Capabilities API lists them.
//
// Hardware-free so test/test_capi_tables can check every entry against the spec's limits
// (a label too long or a comma in a command would make a malformed reply line).
// DomeCapi.h serves them.
//-----------------------------------------------------------------------------------------------
#pragma once

#include <stdint.h>

#include "CapiServoTable.h"

// A servo's default full-travel time: the DM: sequences' normal move time
// (DOME_MOVE_SPEED in DomeSequences.h; DomeCapi.h checks they match).
static const uint16_t kCapiDefaultSpeedMs = 150;

#define CAPI_GROUP_PANELS "Dome/Panels"
#define CAPI_GROUP_PIES   "Dome/Pie Panels"
#define CAPI_GROUP_HOLOS  "Dome/Holos"

// One entry per servoSettings[] entry, in the same order (the CAPI index is the
// servoSettings[] index). legacyMask, closedUs and openUs are filled in from
// servoSettings[] by capiSetup().
static CapiServoInfo capiServoInfo[] = {
    // channel group             label                    mask managed panel closed open speed
    { "P1",  CAPI_GROUP_PANELS, "Door 4 (P4)",            0, false, true,  0, 0, kCapiDefaultSpeedMs },
    { "P2",  CAPI_GROUP_PANELS, "Door 3 (P3)",            0, false, true,  0, 0, kCapiDefaultSpeedMs },
    { "P3",  CAPI_GROUP_PANELS, "Door 2 (P2)",            0, false, true,  0, 0, kCapiDefaultSpeedMs },
    { "P4",  CAPI_GROUP_PANELS, "Door 1 (P1)",            0, false, true,  0, 0, kCapiDefaultSpeedMs },
    { "P5",  CAPI_GROUP_PANELS, "Door 5 (P7)",            0, false, true,  0, 0, kCapiDefaultSpeedMs },
    { "P6",  CAPI_GROUP_PANELS, "Door 9 (P10)",           0, false, true,  0, 0, kCapiDefaultSpeedMs },
    { "P7",  CAPI_GROUP_PANELS, "Mini Door 2 (P11)",      0, false, true,  0, 0, kCapiDefaultSpeedMs },
    { "P8",  CAPI_GROUP_PANELS, "Mini PSI Door (P13)",    0, false, true,  0, 0, kCapiDefaultSpeedMs },
    { "P9",  CAPI_GROUP_PIES,   "Pie Panel 1 (PP1)",      0, false, true,  0, 0, kCapiDefaultSpeedMs },
    { "P10", CAPI_GROUP_PIES,   "Pie Panel 2 (PP2)",      0, false, true,  0, 0, kCapiDefaultSpeedMs },
    { "P11", CAPI_GROUP_PIES,   "Pie Panel 3 (PP5)",      0, false, true,  0, 0, kCapiDefaultSpeedMs },
    { "P12", CAPI_GROUP_PIES,   "Pie Panel 4 (PP6)",      0, false, true,  0, 0, kCapiDefaultSpeedMs },
    { "P13", CAPI_GROUP_PIES,   "Dome Top Panel",         0, false, true,  0, 0, kCapiDefaultSpeedMs },
    { "P17", CAPI_GROUP_HOLOS,  "Front Holo Horizontal",  0, true,  false, 0, 0, kCapiDefaultSpeedMs },
    { "P18", CAPI_GROUP_HOLOS,  "Front Holo Vertical",    0, true,  false, 0, 0, kCapiDefaultSpeedMs },
    { "P19", CAPI_GROUP_HOLOS,  "Top Holo Horizontal",    0, true,  false, 0, 0, kCapiDefaultSpeedMs },
    { "P20", CAPI_GROUP_HOLOS,  "Top Holo Vertical",      0, true,  false, 0, 0, kCapiDefaultSpeedMs },
    { "P21", CAPI_GROUP_HOLOS,  "Rear Holo Vertical",     0, true,  false, 0, 0, kCapiDefaultSpeedMs },
    { "P22", CAPI_GROUP_HOLOS,  "Rear Holo Horizontal",   0, true,  false, 0, 0, kCapiDefaultSpeedMs },
};

// The command prefixes the board acts on, which discovery reports (CAPS,PREFIX) so a
// client can route a typed command line here. Every Marcduino prefix this firmware
// handles except $ (sound): sound is off by default on this board, and another board
// usually plays it. Separated by spaces.
#define CAPI_COMMAND_PREFIXES "DM: : * @ #AP ~RT"

struct CapiCommandInfo
{
    const char* command;
    const char* description;
};

static const CapiCommandInfo capiCommandInfo[] = {
    { "DM:STOP",          "Stop the running sequence and close the panels" },
    { "DM:RESET",         "Close the panels and clear an emergency stop" },
    { "DM:ESTOP",         "Emergency stop: freeze every panel until DM:RESET" },
    { "DM:PIES",          "Open and close the pie panels" },
    { "DM:LOWER",         "Open and close the lower panels" },
    { "DM:OPENALL",       "Open and close every panel" },
    { "DM:LEIA",          "Leia message" },
    { "DM:LEIAFULL",      "Full Leia message" },
    { "DM:HEART",         "Heart sequence" },
    { "DM:HELLO",         "Hello There wave" },
    { "DM:FAREWELL",      "Farewell sequence" },
    { "DM:SCREAM",        "Scream" },
    { "DM:FLUTTER",       "Flutter the panels" },
    { "DM:OVERLOAD",      "Overload" },
    { "DM:BLOOM",         "Bloom the pie panels" },
    { "DM:CANTINA",       "Cantina dance" },
    { "DM:ALARM",         "Alarm" },
    { "DM:DISCO",         "Disco" },
    { "DM:ROCKMARCH",     "Rock march" },
    { "DM:VADER",         "Imperial march" },
    { "DM:SESCREAM",      "Marcduino scream" },
    { "DM:WAVE",          "Marcduino panel wave" },
    { "DM:SMIRKWAVE",     "Marcduino fast panel wave" },
    { "DM:OCWAVE",        "Marcduino open-close wave" },
    { "DM:BEEPCANTINA",   "Marcduino beep cantina" },
    { "DM:SHORT",         "Marcduino short circuit" },
    { "DM:SECANTINA",     "Marcduino cantina" },
    { "DM:SELEIA",        "Marcduino Leia message" },
    { "DM:SCREAMNOPANEL", "Scream without moving the panels" },
    { "DM:SCREAMPANEL",   "Scream panel motion only" },
    { "DM:WAVEPANEL",     "Panel wave without sound" },
    { "DM:SMIRKWAVEPANEL","Fast panel wave without sound" },
    { "DM:OPENWAVE",      "Open-close wave" },
    { "DM:MARCHINGANTS",  "Marching ants" },
    { "DM:FAINT",         "Faint" },
    { "DM:RYTHMIC",       "Rhythmic open and close" },
    { "DM:HARLEMSHAKE",   "Harlem Shake" },
    { "DM:GIRLONFIRE",    "Girl on Fire" },
    { "DM:YODA",          "Yoda" },
    { "DM:PIEPCT0",       "Pie panels to a percentage open: DM:PIEPCT0 to DM:PIEPCT100" },
    { "DM:WAVEPCT0",      "Wave panel to a percentage open: DM:WAVEPCT0 to DM:WAVEPCT100" },
};
