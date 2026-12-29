# Fit-check plate

[`fit_check_plate.stl`](fit_check_plate.stl) replaces plate 00 for a build with parts bought elsewhere: it tests each bought part against the printed part that holds it. About 3.5 h and 32 g at the [usual settings](../README.md#settings), no supports.

| Piece | Try in it | Before plate |
| --- | --- | --- |
| Horn gauge: 0.15, 0.25, 0.35, 0.45 mm clearance (1 to 4 dots; the design uses 0.25) | single-arm MG90S horn | 08, 11 |
| Crank arm | horn, M3 screw and nut, ball | 11 |
| Antenna interface | double-arm horn, trimmed to 15 mm | 06 |
| Servo frame | an MG90S and its ear screws | 08, 09 |
| Yaw coupler, first 4 mm | single-arm horn | 08 |
| Bearing rings | the 6012 bearing, inside and outside | 07, 09 |
| Foot panel | USB-C board, DC jack, KCD11 switch | 07 |

Rebuild it with `tools/print_art/make_fit_check.py`.
