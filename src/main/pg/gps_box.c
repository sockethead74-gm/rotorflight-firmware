#include "platform.h"
#ifdef USE_GPS_HOLD
#include "pg/pg_ids.h"
#include "pg/gps_box.h"
PG_REGISTER_WITH_RESET_TEMPLATE(gpsBoxConfig_t,gpsBoxConfig,PG_GPS_BOX,0);
PG_RESET_TEMPLATE(gpsBoxConfig_t,gpsBoxConfig,.dims={5,5,10,5,-5,5},.aux_channel=0,.aux_min_us=1300,.aux_max_us=1699);
#endif
