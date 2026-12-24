#pragma once

// Entity ids of 1.x that the new unique ids would not give by themselves. These lines are
// permanent: Home Assistant applies def_ent_id again whenever a deleted entry is restored.
#define HA_OID_pm25 , HAKIT_DEVICE_ID "_pm2_5"
