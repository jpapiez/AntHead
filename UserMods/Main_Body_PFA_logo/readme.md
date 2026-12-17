# MainBody with PrintersForAnts logo LED option
<p align="center"><img width="700" src="assets/MainBody_PFA.png"></p>

Adds a PrintersForAnts (PFA) ant-head logo as an LED logo option, alongside the stock
Micron, Voron, SaladFork and StealthFork logos.

## Which parts are in this mod
Only the modified parts are here. Everything else is the stock AntHead part from the main repository.

| Part | File | Replaces |
|---|---|---|
| LED diffuser | `STLs/[c]_diffuser_PFA_x1.stl` | `STLs/LEDs/[c]_diffuser_<logo>.stl` |
| Light shield | `STLs/[o]_light_shield_PFA_x1.stl` | `STLs/LEDs/[o]_light_shield_<logo>_x1.stl` |
| Main body, O2 | `STLs/ant_head_main_body_PFA_o2_{sf,hf,uhf}_x1.stl` | `STLs/Main_Bodies/O2/<logo>/...` |
| Main body, Sherpa | `STLs/ant_head_main_body_PFA_sherpa_{sf,hf,uhf}_x1.stl` | `STLs/Main_Bodies/Sherpa/<logo>/...` |

Print one main body to match your extruder (O2 or Sherpa) and hotend length (sf / hf / uhf),
plus one diffuser and one light shield. The LED carrier and all other parts are stock.
The print orientation and colour conventions are the same as the stock parts.

## How the parts were made
Each part starts from the stock Micron-logo part, so the LED cavity, diffuser plate and
shield outline match the stock ones exactly:
* Main bodies: the Micron window is filled and the PFA window is cut through the logo wall.
* Diffuser: the Micron logo is removed above the 2.2 mm plate and the PFA logo is extruded to
  the stock 5.2 mm height, inset 0.1 mm from the window (the same clearance the stock diffuser uses).
  Like all four stock diffusers, the top edge of the logo has a 45 degree lead-in chamfer,
  0.2 mm tall and 0.2 mm wide (z = 5.0 to 5.2 mm), measured from the stock STLs.
* Light shield: the Micron hole is filled and the PFA window is cut.

The logo position and rotation are taken from the stock Micron window of each body, so the logo
reads upright the same way the Micron logo does (see `assets/PFA_vs_Micron_windows.png`).

`CAD/` contains:
* `generate_pfa_parts.py`, which regenerates every STL from the stock STLs:
  `python UserMods/Main_Body_PFA_logo/CAD/generate_pfa_parts.py`
  (needs Python 3.10+ with `trimesh manifold3d shapely numpy`; `ezdxf` and `cadquery` are optional, for the DXF/STEP outlines).
* `pfa_logo.py`, the redrawn printable logo.
* `pfa_logo.svg`, `pfa_logo.dxf` and `pfa_logo_window_1mm.stp`, which hold the window outline
  (8.5 x 8.9 mm, front view) so you can cut it into the native CAD yourself.

## Differences from the source artwork
At the window size (about 9 mm), the gaps in the original logo would be about 0.2 mm wide, too thin to print.
So the logo was redrawn:
* It is stretched 1.2x horizontally to make room for the gaps.
* The gaps (webs) are 0.6 mm and the window strokes are at least 0.8 mm (at least 0.6 mm on the diffuser).
* The two side slivers are widened and sharp tips are blunted by 0.2 mm.
* The window walls are straight; there is no face chamfer.

The stock logos use strokes and webs of 1.5 mm or more, so this logo is noticeably finer.

## Be careful
* **Not printed or test-fitted yet.** The geometry is checked (all STLs are watertight and the
  diffuser lines up with the window and cavity), but print quality, diffuser fit and light
  bleed are unverified.
* The 0.6 mm webs need a well-tuned printer and a 0.4 mm nozzle or smaller. The logo face prints
  on the bed, so elephant's foot can close the webs; tune first-layer squish or elephant-foot
  compensation, or use a stock logo instead.
* The diffuser logo pieces are small. Take care when you remove the diffuser from the bed and press it into the body.
* The diffuser lead-in chamfer is the same size as on the stock diffusers, but on this finer logo it
  leaves only about 0.2 mm of flat top on the thinnest 0.6 mm strokes. Whether it helps the logo enter the window,
  and whether those thin tops print cleanly, is not tested.

## Hardware needed for this mod
Nothing extra. The hardware is the same as for the stock LED logo option.
