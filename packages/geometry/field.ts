import type { Point } from '../project/schema.ts'

// Independently drawn nominal reference. See docs/field-map.md for sources,
// which dimensions are stated by FIRST, and which positions are illustrative.
export const BIOBUZZ_FIELD = {
  width: 144,
  height: 144,
  tileSize: 24,
  frame: { x: 0, y: 0, width: 49.46, height: 38.95 },
  hiveCenters: [{ x: -12.75, y: 0 }, { x: 12.75, y: 0 }],
  loadingZones: [
    { alliance: 'red', x: -66.5, y: 36, width: 11, height: 23 },
    { alliance: 'blue', x: 66.5, y: -36, width: 11, height: 23 },
  ],
  gardens: [
    { alliance: 'red', x: -60.5, y: -71, width: 23, height: 2 },
    { alliance: 'blue', x: 60.5, y: 71, width: 23, height: 2 },
  ],
  // Nominal tile seams from Figure 9-4; the 3-inch wall inset is illustrative.
  // The 4-inch opening is not the complete flower collision footprint.
  flowers: [
    { x: -24, y: 69 }, { x: 69, y: 24 },
    { x: 24, y: -69 }, { x: -69, y: -24 },
  ],
  flowerOpeningDiameter: 4,
} as const

// The online Pedro visualizer uses a corner origin on its 144-inch preset.
// Pedro's core accepts either origin; exported robot paths keep the planner's
// centered coordinates, so no translation is silently applied to robot code.
export function fieldCenterToCorner(point: Point, width = 144, height = 144): Point {
  return { x: point.x + width / 2, y: point.y + height / 2 }
}

export function fieldCornerToCenter(point: Point, width = 144, height = 144): Point {
  return { x: point.x - width / 2, y: point.y - height / 2 }
}
