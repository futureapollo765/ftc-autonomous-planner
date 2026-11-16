import assert from 'node:assert/strict'
import test from 'node:test'
import { fieldCenterToCorner, fieldCornerToCenter } from './field.ts'

test('visualizer origin translation preserves field orientation and round-trips', () => {
  assert.deepEqual(fieldCenterToCorner({ x: -72, y: -72 }), { x: 0, y: 0 })
  assert.deepEqual(fieldCenterToCorner({ x: 72, y: 72 }), { x: 144, y: 144 })
  const point = { x: -35.25, y: 48.5 }
  assert.deepEqual(fieldCornerToCenter(fieldCenterToCorner(point)), point)
  assert.deepEqual(fieldCornerToCenter({ x: 36, y: 20 }, 96, 80), { x: -12, y: -20 })
})
