# BIOBUZZ field reference

The optional **BIOBUZZ 2026–27** preset is an independently drawn, nominal
144 × 144 inch reference for the FTC game. It is a planning backdrop. It does
not implement obstacle avoidance, collision detection, scoring, ball motion,
raised structure clearance, or a match simulator. Pedro follows the path that
the team creates; it does not route around field objects automatically.

## Sources and accuracy

Reviewed on November 16, 2026:

- [FIRST Competition Manual, Section 9](https://ftc-resources.firstinspires.org/ftc/game/manual-09),
  version TU06: sections 9.1–9.7 and Figures 9-2 through 9-12.
- [FIRST playing field resources](https://ftc-resources.firstinspires.org/ftc/field)
  for the official CAD model, setup guide, and acceptance checklist.
- [BIOBUZZ Simulator by Largo Robotics](https://woodjame.github.io/Biobuzz-auto-simulation/)
  as a user-interface and field-orientation reference.
- [Pedro Pathing Visualizer](https://visualizer.pedropathing.com) as a reference
  for editable Bezier control points and heading interpolation.

FIRST describes the manual diagrams and their dimensions as nominal. Section
9.1 directs teams to the official CAD model and field setup resources and notes
general dimensional tolerances of approximately ±1 inch. The local map is not
a replacement for those resources or measurements on the event field.

The backdrop uses these stated nominal dimensions:

| Element | Representation |
| --- | --- |
| Field | 144 × 144 inches; nominal 24-inch tiles |
| Loading zones | 11 inches deep × 23 inches along the side wall |
| Gardens | 23 × 2 inches, in opposite corners |
| Hive frame base | 49.46 × 38.95 inches, centered on the field |
| Hive center spacing | 25.5 inches; colored symbols indicate each alliance's hive |
| Flower openings | 4-inch circles; four flowers |

Zone placement follows the nominal tile-seam relationships shown in Figures
9-2 and 9-4: red loading lies on the left wall between the +24 and +48 inch
seams, blue loading is mirrored, red garden is at the audience-side left
corner, and blue garden is at the opposite corner. A 23-inch zone is centered
within its nominal 24-inch tile span. Flowers are drawn at the indicated tile
seams with an illustrative 3-inch inset from the wall. Their exact centers,
base footprints, hardware and clearance envelopes have **not** been modeled.

The rectangular frame outline represents its base dimensions, not a solid
obstacle or the swept extent of the moving hives. The red and blue hive marks
are schematic, not scaled cell footprints. Review both horizontal and vertical
clearance against official geometry and the real robot before running a route.

## Coordinates and odometry

The planner stores field poses in inches, with the origin at field center.
Positive X points toward the blue alliance wall (right), positive Y points
away from the audience (up), heading zero points along +X, and positive heading
is counterclockwise. Red is on the audience's left, following FIRST's section
9.5 orientation.

The online Pedro visualizer and the referenced simulator's Pedro mode use a
corner origin. For their nominal 144-inch field, convert a planner point using
`cornerX = centerX + 72` and `cornerY = centerY + 72`; subtract 72 in each axis
to return. Heading does not change. This is an origin translation, not an
alliance mirror. The helpers in `packages/geometry/field.ts` perform that
translation explicitly. No external visualizer project-file import is implied.

Pedro's robot library supports the planner's centered coordinates directly.
The generated route, starting pose and custom localizer therefore all retain
that same frame; the exporter does not silently add 72 inches. Tracking wheel
positions and rolling directions remain robot-relative. Changing this visual
backdrop has no effect on the configured pose origin or wheel-offset
compensation.

## Asset provenance and privacy

All shapes in this backdrop are drawn locally from the nominal facts above.
No simulator code, graphics, field textures, or game models are bundled. The
Largo simulator's [license](https://github.com/woodjame/Biobuzz-auto-simulation/blob/main/LICENSE.md)
reserves redistribution and derivative-use rights; the reference is linked
rather than embedded. Selecting the preset makes no network requests to the
simulator, Pedro visualizer, FIRST, or a telemetry service.
