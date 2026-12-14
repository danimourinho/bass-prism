#ifndef DISTRHO_PLUGIN_INFO_H_INCLUDED
#define DISTRHO_PLUGIN_INFO_H_INCLUDED

// Rename these together with the TTL (see docs/lv2-and-mod-rules.md).
#define DISTRHO_PLUGIN_BRAND "HLG Audio Labs"
#define DISTRHO_PLUGIN_NAME "Bass Prism"
#define DISTRHO_PLUGIN_URI "urn:mod-cookbook:bass-prism"
#define DISTRHO_PLUGIN_HAS_UI 0
#define DISTRHO_PLUGIN_IS_RT_SAFE 1
#define DISTRHO_PLUGIN_NUM_INPUTS 1
#define DISTRHO_PLUGIN_NUM_OUTPUTS 1
#define DISTRHO_PLUGIN_WANT_STATE 1   // the cabinet IR file is a state (a file path)

// Control ports, in TTL order (indices start after the audio ports and the two event ports).
// The bypass port is always last.
enum Parameters {
    kLowComp = 0,
    kLowLevel,
    kMidDrive,
    kMidLevel,
    kHighDrive,
    kHighLevel,
    kLowMidSplit,
    kMidHighSplit,
    kOutput,
    kFeed,
    kLowMute,
    kMidMute,
    kHighMute,
    kCabOn,     // cabinet IR on/off
    kCabLow,    // Low band through the cabinet too
    kBypass,
    kParameterCount
};

#endif
