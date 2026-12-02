local Map = require("map.core").new("rmuc")
local action = require("action")
local request = require("util.scheduler").request
local bb = require("blackboard").singleton()

local Points = {
	-- 己方半场

	kOrigin = Map:point("kBegin", { x = 4.3, y = 8.0 }),
	kHome = Map:point("kHome", { x = 2.5, y = 3.0 }),

	kOriginLeft = Map:point("kOriginLeft", { x = 4.3, y = 9.6 }),

	kSelfFortressRight = Map:point("kSelfFortressRight", { x = 6.8, y = 6.0 }),

	kSelfHighlandBegin = Map:point("kSelfHighlandBegin", { x = 6.8, y = 10.0 }),
	kSelfHighlandFinal = Map:point("kSelfHighlandFinal", { x = 6.8, y = 12.0 }),

	kAttackRune = Map:point("kAttackRune", { x = 9.4, y = 10.1 }),
	kAttackOutpost = Map:point("kAttackOutpost", { x = 12.2, y = 13.3 }),

	kBehindOutpost = Map:point("kBehindOutpost", { x = 10.5, y = 4.1 }),
	kSelfStepBegin = Map:point("kSelfStepBegin", { x = 8.75, y = 3.7 }),
	kSelfStepFinal = Map:point("kSelfStepFinal", { x = 8.75, y = 1.7 }),

	kSelfSlopeBegin = Map:point("kSelfSlopeBegin", { x = 11.3, y = 1.6 }),
	kThemSlopeFinal = Map:point("kThemSlopeFinal", { x = 12.6, y = 15.0 }),

	kSelfDoubleStepsBegin = Map:point("kSelfDoubleStepsBegin", { x = 9.2, y = 8.4 }),
	kSelfDoubleStepsFinal = Map:point("kSelfDoubleStepsFinal", { x = 11.8, y = 8.0 }),

	-- 中央高地

	kNearSelfOutpost = Map:point("kNearSelfOutpost", { x = 14.7, y = 4.0 }),
	kNearThemOutpost = Map:point("kNearThemOutpost", { x = 14.7, y = 12.0 }),

	-- 对方半场

	kThemDoubleStepsBegin = Map:point("kThemDoubleStepsBegin", { x = 20.0, y = 7.8 }),
	kThemDoubleStepsFinal = Map:point("kThemDoubleStepsFinal", { x = 17.6, y = 8.0 }),

	kThemStepBegin = Map:point("kThemStepBegin", { x = 20.5, y = 12.3 }),
	kThemStepFinal = Map:point("kThemStepFinal", { x = 20.5, y = 14.3 }),

	kThemHighlandBegin = Map:point("kThemHighlandBegin", { x = 21.8, y = 6.4 }),
	kThemHighlandFinal = Map:point("kThemHighlandFinal", { x = 21.8, y = 4.3 }),

	kThemThigh = Map:point("kThemThigh", { x = 21.8, y = 1.4 }),

	kAttackBase = Map:point("kAttackBase", { x = 27.7, y = 6.4 }),

	kAttackBaseFront = Map:point("kAttackBaseFront", { x = 24.3, y = 8.0 }),
}

-- 临时测试：坐标缩小
-- for _, p in pairs(Points) do
--  p.x = p.x * 0.2
--  p.y = p.y * 0.2
-- end

local function rough_navigate(from, to)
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

-- 跨越地形任务：正向 from -> to，反向 to -> from
local function cross_step(is_forward)
	return function(from, to)
		action:navigate(from)
		request:wait_until {
			monitor = function()
				return bb.condition.near(to, 0.15)
			end,
			timeout = 5,
		}
		action:cancel_target()

		action:update_supercap_boost(true)
		local success = action:blocking_cross_step(math.atan(to.y - from.y, to.x - from.x), is_forward)
		action:update_supercap_boost(false)
		return success
	end
end

-- ==================== rough_navigate ====================

-- 出生区
Map:connect(Points.kOrigin, Points.kHome) { rough_navigate, rough_navigate }
Map:connect(Points.kOrigin, Points.kOriginLeft) { rough_navigate, rough_navigate }
Map:connect(Points.kOrigin, Points.kSelfFortressRight) { rough_navigate, rough_navigate }
Map:connect(Points.kOriginLeft, Points.kSelfHighlandBegin) { rough_navigate, rough_navigate }

-- 己方上路（高地 - 符点 - 前哨）
Map:connect(Points.kSelfHighlandBegin, Points.kAttackRune) { rough_navigate, rough_navigate }
Map:connect(Points.kAttackRune, Points.kAttackOutpost) { rough_navigate, rough_navigate }
Map:connect(Points.kSelfHighlandFinal, Points.kThemSlopeFinal) { rough_navigate, rough_navigate }

-- 己方下路（双台阶 - 台阶 - 坡道）
Map:connect(Points.kSelfHighlandBegin, Points.kSelfDoubleStepsBegin) { rough_navigate, rough_navigate }
Map:connect(Points.kSelfDoubleStepsBegin, Points.kSelfFortressRight) { rough_navigate, rough_navigate }
Map:connect(Points.kSelfDoubleStepsBegin, Points.kSelfStepBegin) { rough_navigate, rough_navigate }
Map:connect(Points.kSelfStepBegin, Points.kSelfFortressRight) { rough_navigate, rough_navigate }
Map:connect(Points.kSelfStepBegin, Points.kBehindOutpost) { rough_navigate, rough_navigate }
Map:connect(Points.kSelfStepFinal, Points.kSelfSlopeBegin) { rough_navigate, rough_navigate }
Map:connect(Points.kSelfSlopeBegin, Points.kNearSelfOutpost) { rough_navigate, rough_navigate }

-- 中央区（双台阶终点 - 两个前哨观察位构成的环）
Map:connect(Points.kSelfDoubleStepsFinal, Points.kNearSelfOutpost) { rough_navigate, rough_navigate }
Map:connect(Points.kNearSelfOutpost, Points.kThemDoubleStepsFinal) { rough_navigate, rough_navigate }
Map:connect(Points.kThemDoubleStepsFinal, Points.kNearThemOutpost) { rough_navigate, rough_navigate }
Map:connect(Points.kNearThemOutpost, Points.kSelfDoubleStepsFinal) { rough_navigate, rough_navigate }

-- 对方半场
Map:connect(Points.kNearThemOutpost, Points.kThemStepFinal) { rough_navigate, rough_navigate }
Map:connect(Points.kThemStepBegin, Points.kThemDoubleStepsBegin) { rough_navigate, rough_navigate }
Map:connect(Points.kThemDoubleStepsBegin, Points.kThemHighlandBegin) { rough_navigate, rough_navigate }
Map:connect(Points.kThemHighlandFinal, Points.kThemThigh) { rough_navigate, rough_navigate }
Map:connect(Points.kThemHighlandBegin, Points.kAttackBase) { rough_navigate, rough_navigate }

-- ==================== 坡道（降级为普通边，可合并） ====================

Map:connect(Points.kSelfHighlandBegin, Points.kSelfHighlandFinal) { rough_navigate, rough_navigate }
Map:connect(Points.kThemHighlandBegin, Points.kThemHighlandFinal) { rough_navigate, rough_navigate }

-- ==================== 台阶（合并屏障，单独跨越） ====================

Map:connect_step(Points.kSelfStepBegin, Points.kSelfStepFinal) { cross_step(true), cross_step(false) }
Map:connect_step(Points.kThemStepBegin, Points.kThemStepFinal) { cross_step(true), cross_step(false) }

Map:connect(Points.kAttackBaseFront, Points.kAttackBase) { rough_navigate, rough_navigate }
Map:connect(Points.kAttackBaseFront, Points.kThemHighlandBegin) { rough_navigate, rough_navigate }
Map:connect(Points.kThemStepBegin, Points.kAttackBaseFront) { rough_navigate, rough_navigate }

bb.context.current = Points.kOrigin

local M = {
	map = Map,
	points = Points,
}

return M
