# Carbon-fibre backplate skin

A 2 mm 3D printed skin that glues over the drawer backplate. The visible face has a two-colour **2/2 twill carbon weave**, and it prints in **4 full-height pieces** on a Creality K2 Plus (350 × 350 bed) with the CFS.

![front view](preview_front.png)

## Dimensions used (from the sketch)

| | mm |
|---|---|
| Overall | 1365 wide at top, 1335 along the floor, 280 high |
| Bottom-left notch | 30 wide × 15 high |
| Rails | 30 top, 30 bottom → openings are 220 high |
| Across | 70 · **385** · 50 · **347** · 155 · **347** · 10 (= 1364, so 1365 checks out) |

All three openings are 220 high (confirmed). Change any dimension in the `PARAMETERS` block of `make_skin.py` and re-run.

## Files

- `stl/RxCy_base.stl` + `stl/RxCy_weave.stl`: one pair per piece, C1 to C4 from left to right (see the image above). Each piece is 341 × 280 mm, about 55–135 g.
- `make_skin.py` generates the files. `preview.py` draws the preview images.

The STLs are already **flipped face-down** and mirrored correctly for that, so the visible face is the bed side. Don't flip them in the slicer.

## Printing the carbon look

**Two-colour with the CFS, recommended** (Creality Print)
1. Select both files of a piece and drag them in together. Answer **Yes** to "load as a single object with multiple parts".
   Print one piece per plate; at 341 mm the pieces only just fit the 350 bed, so skip the brim and the purge tower if your slicer will let you place it, or put the tower in a corner left free by the openings.
2. `_base` → **matte black** (CFS slot 1). `_weave` → **dark grey / charcoal** (CFS slot 2), or silk black for a subtle look.
3. The weave is only the first 0.4 mm (2 layers), so colour changes and purge only happen on those layers.
4. Use a smooth PEI or glass plate for a gloss "resin" face, or the textured plate for a satin finish. Use a 0.2 mm layer height so the chamfers come out as modelled.

**Single colour**
Load only `_base.stl` and print in PLA-CF / PETG-CF, which gives a matte carbon texture. For an extra effect, load `_weave.stl` as a **modifier** and give it a different bottom/solid-infill line direction (e.g. 45° vs 135°). The weave then shows up as a sheen pattern.

## Fitting

- The weave runs continuously across joints. Every joint has a small V-chamfer so it reads as a deliberate panel line.
- Dry-fit everything first. Then bond with contact adhesive or thin VHB tape. Start from the openings' edges and work outwards.
- The joints only cross the 30 mm top and bottom rails, so there are just 8 short seams in total.
- For a smaller printer, re-run with its bed size, e.g. `python3 make_skin.py --bed 256 256` (12 pieces).
- `--lip 6` adds a 1.2 mm return lip that wraps into each opening. It's off by default because it may rub on the drawer slides.

Requirements: `pip install manifold3d trimesh shapely numpy matplotlib`
