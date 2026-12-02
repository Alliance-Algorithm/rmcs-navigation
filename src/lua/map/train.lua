local Map = require("map.core").new("战队")
local action = require("action")
local request = require("util.scheduler").request
local bb = require("blackboard").singleton()

local Points = {
	kOrigin = Map:point("kBegin", { x = 10.0, y = 4.0 }),
	kAttackInLeft = Map:point("kAttackInLeft", { x = 11.0, y = 6.4 }),
	kAttackInRight = Map:point("kAttackInRight", { x = 12.6, y = 4.2 }),
	kStepBegin = Map:point("kStepBegin", { x = 12.5, y = 3.2 }),
	kStepFinal = Map:point("kStepFinal", { x = 12.5, y = 1.8 }),
	kUnderSlope = Map:point("kUnderSlope", { x = 14.7, y = 1.9 }),
	kUnderRune = Map:point("kUnderRune", { x = 14.7, y = 1.9 }),
	kAttackAtHole = Map:point("kAttackAtHole", { x = 14.7, y = 1.9 }),
}

local function navigate(from, to)
	action:navigate(to)
	action:info("navigate to " .. to.x .. ", " .. to.y)
	local distance = math.sqrt((to.x - from.x) ^ 2 + (to.y - from.y) ^ 2)
	local timeout = request:wait_until {
		monitor = function()
			return bb.condition.near(to, 0.5)
		end,
		timeout = 10 + distance / 2,
	}
	if timeout then
		action:fuck("navigate timeout, current x=" .. bb.user.x .. " y=" .. bb.user.y)
	end
	return not timeout
end

Map:connect(Points.kOrigin, Points.kAttackInLeft) { navigate, navigate }
Map:connect(Points.kOrigin, Points.kAttackInRight) { navigate, navigate }
Map:connect(Points.kAttackInRight, Points.kStepBegin) { navigate, navigate }
Map:connect_step(Points.kStepBegin, Points.kStepFinal) {
	function(from, to)
		action:cancel_target()
		action:update_supercap_boost(true)
		local success = action:blocking_cross_step(math.atan(to.y - from.y, to.x - from.x), true)
		action:update_supercap_boost(false)
		return success
	end,
	function(from, to)
		action:cancel_target()
		action:update_supercap_boost(true)
		local success = action:blocking_cross_step(math.atan(to.y - from.y, to.x - from.x), false)
		action:update_supercap_boost(false)
		return success
	end,
}
Map:connect(Points.kStepFinal, Points.kUnderSlope) { navigate, navigate }
Map:connect(Points.kUnderSlope, Points.kUnderRune) { navigate, navigate }
Map:connect(Points.kUnderRune, Points.kAttackAtHole) { navigate, navigate }

return {
	map = Map,
	points = Points,
}
