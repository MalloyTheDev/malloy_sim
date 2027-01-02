-- A chain of beads, tied to one so heavy that it hardly moves, and thrown sideways, the
-- far end fastest. For a scene with springs, which has no gravity: the chain swings about
-- its heavy end.

local links = param("Links", 20, 1, 2000)
local stiffness = param("Stiffness", 500.0, 1.0, 10000.0)

local last = bead {name = "anchor", mass = 1e6}
for i = 1, links do
  local this = bead {mass = 0.1, at = {0.25 * i, 0, 0}, velocity = {0, 0, -0.02 * i}}
  spring {a = last, b = this, stiffness = stiffness, damping = 0.05}
  last = this
end
