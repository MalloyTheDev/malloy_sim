-- Particles in a grid, thrown in directions that a number picks: the same number gives the
-- same gas. For a scene with colliding particles, in the box of its walls.

local side = param("Particles along a side", 6, 2, 21)
local speed = param("Speed", 2.0, 0.0, 1000.0)
local radius = param("Radius", 0.05, 0.001, 1.0)
local seed = param("Start of the random numbers", 1, 1, 1000000)

local walls = scene.bounds
local random_number = random(seed)

-- The place of number i of a side, between the walls x0 and x1.
local function between(x0, x1, i) return x0 + (x1 - x0) * (i - 0.5) / side end

for _, axis in ipairs({"x", "y", "z"}) do
  local room = (walls["max_" .. axis] - walls["min_" .. axis]) / side
  assert(room > 2 * radius, "the particles do not fit: take fewer or smaller ones")
end

for i = 1, side do
  for j = 1, side do
    for k = 1, side do
      -- A direction with no side preferred: a height on the sphere, and an angle round it.
      local up = random_number(-1, 1)
      local around = random_number(0, 2 * math.pi)
      local flat = math.sqrt(1 - up * up)
      particle {
        mass = 1,
        radius = radius,
        at = {
          between(walls.min_x, walls.max_x, i),
          between(walls.min_y, walls.max_y, j),
          between(walls.min_z, walls.max_z, k),
        },
        velocity = {speed * flat * math.cos(around), speed * flat * math.sin(around), speed * up},
      }
    end
  end
end
