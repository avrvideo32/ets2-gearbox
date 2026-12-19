#pragma once

// This header is compiled as part of ecodrive_core. DLL-only definitions
// belong to the plugin wrapper target and must never leak into the core.
#if defined(_USRDLL) || defined(SCS_PLUGIN_EXPORTS)
#error "ecodrive_core must not be compiled with plugin DLL export definitions"
#endif
