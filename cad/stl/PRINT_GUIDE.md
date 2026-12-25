# Print guide, gear drive (2026-12-24)
All files are in mm and already lie in their print orientation. The number after "x" in a file name is how many to print. Largest part 171 x 127 x 131 mm, so every part fits the A1 (256 mm cube) and the H2S.

**Material:** PETG on either printer. ASA in the enclosed H2S is better for a hot roof. Do not use PLA outdoors.
**Settings:** 0.4 mm nozzle, 0.2 mm layers. Print sizes are nominal; no scaling needed.

| Part | Qty | Walls / infill | Notes |
|---|---|---|---|
| 00 fit test | 1 | 4 / 40 % | Print first, see below |
| 01, 02 gearbox plates A, B | 2 each | 6 / 50 % | No support needed; A has small 1.8 mm ledges |
| 03 spacer 44 mm | 8 | solid | Brim |
| 04 pan column 62 mm | 4 | solid | Brim |
| 05-07 shaft spacers | 2 each | solid | |
| 08 encoder holder | 3 | 4 / 40 % | Takes a board up to 19.6 x 28.4 x 1.6 mm. Measure your AS5048A board first |
| 09, 10 magnet caps | 2, 1 | solid | Epoxy onto shaft ends; 6 x 2.5 mm diametric magnet |
| 11 tilt bearing housing | 1 | 6 / 50 % | |
| 12, 13 covers | 1 each | 3 / 15 % | Open side up, no support |

**Fit test:** three pocket sizes for each bearing. One dot = 28.05 / 16.05 mm, two dots = 28.15 / 16.15 mm (used in the parts), three dots = 28.25 / 16.25 mm. The bearing should press in by thumb. If two dots is wrong, change RB12 and RB8 in mech.py, or ask for a new export. The lower holes check the M3 insert (4.0), 12 mm shaft (12.2) and M3 clearance (3.4).

**Filament:** about 1.4 kg if everything in folder 1 were solid, so have more than one 1 kg spool ready.

**Hardware:** 8 M3 heat-set inserts in the plate B edges and 8 M3 x 10 screws (covers); 6 M3 x 20 bolts and nuts (encoder holders, 2 each); 8 M3 x 8 (motors); 4 M5 x 140 and 4 M5 x 75 with nuts (gearbox stacks); 5 bearings 6001-2RS, 4 bearings 688Z.

**Gears (folder 2):** for bench testing. Use steel C45 for the finished tracker, above all the 15T and 16T pinions: printed teeth and keyways will creep and wear under roof heat and gust loads. The printed teeth are 0.06 mm thinner per gear than the steel design. Print solid with 5+ walls. The STEP file keeps the steel versions.

**Not printed:** pan base plate, mast socket, hubs, shafts, yoke, cradle and trim weights (metal); control box (bought IP65 box). The gyro case needs your board's size first.

The covers keep off rain but are not sealed around the shaft or screws.
