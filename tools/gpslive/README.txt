GPSLive v0.6 - GPS Hold / Box Mode v0.12a
Copy WIDGETS into radio SD root; overwrite GPSLive files.
GPST telemetry ID 118 / SID 0x12F0 is unchanged (signed 16-bit, precision 0).
Existing working GPST decoder remains valid. No BSTA/BALT sensors required.
If you added them for v0.12, they are now retired; remove only IDs 119/120
from telemetry slots if desired, preserving all others.
Packed GPST marker bit 14: bits 0..2 Hold state, bit 3 deadband, bits 4..5
Box state, 6 dimensions dirty, 7 unavailable, 8 captured home, 9 home read
permitted. Other bits reserved. Legacy signed Hold-only GPST also supported.
Use existing Alt telemetry for display; FC enforces fused relative altitude.
No polling: one disarmed GET/ACK per sync event and a one-time captured home
read during the existing safe window. Full-screen foreground widget only.
Keep RF2 closed while syncing. If sync fails reopen while disarmed.
First healthy arm captures FC home/heading. With motor power disconnected
and blades removed, arm with Box switch off, wait for home, select Box.
Box banner shows ARMED/ACTIVE/VIOLATED/UNAVAILABLE distinct from normal Hold.
A box outline requires synchronized dimensions and captured home reference.
Default small box is for walking tests only; no guaranteed containment.
Audio clips are carried forward from GPSLive v0.5 unchanged.
Host mock and syntax tests pass; physical radio and flight unvalidated.
