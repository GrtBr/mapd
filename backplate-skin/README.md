# Carbon-fibre backplate skin

A 2 mm 3D printed skin that glues over the drawer backplate. The visible face has a two-colour **2/2 twill carbon weave**, and the 12 pieces fit a 256 × 256 mm bed.

![front view](preview_front.png)

## Dimensions used (from the sketch)

| | mm |
|---|---|
| Overall | 1365 wide at top, 1215 along the floor, 280 high |
| Bottom-left step | 150 wide × 15 high (150 = 1365 − 1215) |
| Rails | 30 top, 30 bottom → openings are 220 high |
| Across | 70 · **385** · 50 · **347** · 155 · **347** · 10 (= 1364, so 1365 checks out) |

Measure the following before you print. Change them in the `PARAMETERS` block of `make_skin.py` if they're off:
- The sketch has a "30" next to the bottom-left step. I treated the step as 150 × 15, because that's what makes 1365 and 1215 agree.
- All three openings are assumed to be the same height (220). In the sketch the left one is drawn slightly lower.

## Files

- `stl/RxCy_base.stl` + `stl/RxCy_weave.stl`: one pair per piece. R1 is the top row and C1 the left column (see the image above).
- `make_skin.py` generates the files. `preview.py` draws the preview images.

The STLs are already **flipped face-down** and mirrored correctly for that, so the visible face is the bed side. Don't flip them in the slicer.

## Printing the carbon look

**Two-colour (AMS / MMU), recommended**
1. Select both files of a piece and drag them in together. Answer **Yes** to "load as a single object with multiple parts".
2. `_base` → **matte black**. `_weave` → **dark grey / charcoal**, or silk black for a subtle look.
3. The weave is only the first 0.4 mm (2 layers), so colour changes and purge only happen on those layers.
4. Use a smooth PEI or glass plate for a gloss "resin" face, or the textured plate for a satin finish. Use a 0.2 mm layer height so the chamfers come out as modelled.

**Single colour**
Load only `_base.stl` and print in PLA-CF / PETG-CF, which gives a matte carbon texture. For an extra effect, load `_weave.stl` as a **modifier** and give it a different bottom/solid-infill line direction (e.g. 45° vs 135°). The weave then shows up as a sheen pattern.

## Fitting

- The weave runs continuously across joints. Every joint has a small V-chamfer so it reads as a deliberate panel line.
- Dry-fit everything first. Then bond with contact adhesive or thin VHB tape. Start from the openings' edges and work outwards.
- Re-run for a bigger printer to get fewer pieces: `python3 make_skin.py --bed 350 320` gives 5 full-height pieces.
- `--lip 6` adds a 1.2 mm return lip that wraps into each opening. It's off by default because it may rub on the drawer slides.

Requirements: `pip install manifold3d trimesh shapely numpy matplotlib`
