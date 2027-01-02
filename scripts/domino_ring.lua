-- Dominoes in a ring, each with its wide side to the next. Push one over.
-- For a scene with solid bodies and a floor at height 0.

local count = param("Stones", 24, 3, 200)
local radius = param("Radius", 3.0, 1.0, 50.0)
local height = param("Height", 1.0, 0.2, 5.0)

-- The inner edges are the closest together.
local inner = radius - 0.3 * height
assert(2 * inner * math.tan(math.pi / count) > 0.15 * height,
       "the stones do not fit: take fewer or lower ones, or a larger radius")

for i = 1, count do
  local angle = 360 * i / count
  box {
    name = "stone " .. i,
    mass = 1,
    size = {0.6 * height, 0.15 * height, height},
    at = {radius * math.cos(math.rad(angle)), radius * math.sin(math.rad(angle)), height / 2},
    angle = angle,
  }
end
