-- A star with planets on circular orbits, each farther out and more tilted than the last.
-- For a scene with gravity. The speed of a circular orbit is the square root of
-- g * (mass of the star + mass of the planet) / distance.

local planets = param("Planets", 4, 1, 50)
local star_mass = param("Star mass", 1000.0, 1.0, 1e9)
local first = param("First distance", 4.0, 0.1, 1000.0)
local tilt = param("Tilt for each (degrees)", 5.0, 0.0, 30.0)

local star = body {name = "star", mass = star_mass}

for i = 1, planets do
  local distance = first * 1.5 ^ (i - 1)
  local mass = star_mass * 1e-6
  local speed = math.sqrt(scene.g * (star.mass + mass) / distance)
  local year = 2 * math.pi * distance / speed
  assert(year > 200 * scene.dt, "planet " .. i .. " goes round too fast for the step of " ..
         "this scene: take a lighter star or a larger distance")
  local lean = math.rad(tilt * (i - 1))
  body {
    name = "planet " .. i,
    mass = mass,
    at = {distance, 0, 0},
    velocity = {0, speed * math.cos(lean), speed * math.sin(lean)},
  }
  print(string.format("planet %d goes round in %.4g", i, year))
end
