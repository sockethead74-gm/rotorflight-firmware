# RF2 overlay for GPS Hold v0.7
Install SCRIPTS into the matching Rotorflight 4.6 RF2 SD card installation. This is an overlay, not the entire stock RF2 distribution.
Remove the old RF2/PAGES/unified_hold.lua, hold3d.lua and RF2/MSP/mspUnified.lua, msp3dHold.lua and their compiled .luac counterparts; remove cached compiled menu/UI scripts if necessary. The updated pages.lua replaces both entries with GPS Hold. Do not overwrite unrelated base scripts except for the named overlay files.
The page requires the v0.7 firmware's GH7 protocol and rejects older firmware replies. Configure only disarmed. Save verifies the values after the atomic commit.

Gains display as integer CLI values; range labels are read-only. GPS Hold v0.7 page title identifies the matching overlay.

Raw numeric fields match CLI values; x10 denotes tenths of the displayed physical unit. Units and range are fixed suffixes on the parameter line.
