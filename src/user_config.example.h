// Copy this file to src/user_config.h and edit it. user_config.h is listed in
// .gitignore, so your own device addresses stay out of the repository.
#pragma once

// MAC addresses of your SwitchBot meters (lower case, colon separated).
// Written to NVS only on the first boot; later use `devices allow|deny <mac>`.
#define SBM_ALLOWLIST_SEED "aa:bb:cc:dd:ee:01", "aa:bb:cc:dd:ee:02"
