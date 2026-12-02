local Map = require("map.core").new("tcd-train")
local action = require("action")
local request = require("util.scheduler").request
local bb = require("blackboard").singleton()

local Points = {
	kOrigin = Map:point("kOrigin", { x = 2.8, y = 8.5 }),
	-- kStep1 = Map:point("kStep1", { x = 0.0, y = 8.6 }),
	-- kStep2 = Map:point("kStep2", { x = -0.2, y = 9.5 }),
	-- kStep3 = Map:point("kStep3", { x = 2.3, y = 9.6 }),
	kStep4 = Map:point("kStep4", { x = 2.0, y = 10.7 }),
	-- kStep5 = Map:point("kStep5", { x = -2.2, y = 10.7 }),
	kLand = Map:point("kLand", { x = -2.0, y = 5.2 }),
	-- kStep6 = Map:point("kStep6", { x = -2.5, y = 5.0 }),
	-- kStep7 = Map:point("kStep7", { x = 1.9, y = 5.6 }),
}

local function navigate(from, to)
	action:navigate(to)
	action:info("navigate to " .. to.x .. ", " .. to.y)
	local distance = math.sqrt((to.x - from.x) ^ 2 + (to.y - from.y) ^ 2)
	local timeout = request:wait_until {
		monitor = function()
			return bb.condition.near(to, 0.5)
		end,
		timeout = 20 + distance / 2,
	}
	if timeout then
		action:fuck("navigate timeout, current x=" .. bb.user.x .. " y=" .. bb.user.y)
	end
	return not timeout
end

-- Map:connect(Points.kOrigin, Points.kStep1) { navigate, navigate }
-- Map:connect(Points.kStep1, Points.kStep2) { navigate, navigate }
Map:connect(Points.kOrigin, Points.kStep4) { navigate, navigate }

-- Map:connect(Points.kStep2, Points.kStep4) { navigate, navigate }
-- Map:connect(Points.kStep3, Points.kStep4) { navigate, navigate }
-- Map:connect(Points.kStep4, Points.kStep5) { navigate, navigate }
Map:connect(Points.kStep4, Points.kLand) { navigate, navigate }
-- Map:connect(Points.kLand, Points.kStep6) { navigate, navigate }
-- Map:connect(Points.kStep6, Points.kStep7) { navigate, navigate }
-- Map:connect(Points.kStep7, Points.kOrigin) { navigate, navigate }
Map:connect(Points.kLand, Points.kOrigin) { navigate, navigate }


return {
	map = Map,
	points = Points,
}
