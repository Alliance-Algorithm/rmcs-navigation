local Map = require("map.core").new()
local action = require("action")
local clock = require("util.clock")
local request = require("util.scheduler").request
local bb = require("blackboard").singleton()

local kLocalMapIgnoreTimeout = 5 -- 秒，忽略 local_map 的看门狗超时
local kLocalMapIgnoreRefresh = 2 -- 秒，跨越期间刷新看门狗超时的周期
local kCrossSpeedScale = 1.5 -- 忽略局部地图穿越时的导航速度增益

local kRoughTolerance = 0.25 -- 米，普通路段到点容差
local kHoleTolerance = 0.15 -- 米，狗洞两端到点容差：入口要对准，出口要确实出洞后才展开云台
local kHoleEntryTimeout = 5 -- 秒，精确到达狗洞入口的时限

local Points = {
	-- 出发点：装配区（工作台）右侧，设为 world 原点 (0, 0)
	kBegin = Map:point("kBegin", { x = 0.000, y = 0.000 }),
	kHoleBegin = Map:point("kHoleBegin", { x = 1.8, y = -0.1 }),
	kHoleEnd = Map:point("kHoleEnd", { x = 4.5, y = -0.1 }),
	kEscape1 = Map:point("kEscape1", { x = 4.7, y = -5.6 }),
	kEscape2 = Map:point("kEscape2", { x = 1.5, y = -5.6 }),
	-- 中央控制区四角
	kPatrol1 = Map:point("kPatrol1", { x = 4.6, y = -3.1 }),
	kPatrol2 = Map:point("kPatrol2", { x = 6.5, y = -3.1 }),
	kPatrol3 = Map:point("kPatrol3", { x = 6.5, y = -4.1 }),
	kPatrol4 = Map:point("kPatrol4", { x = 4.6, y = -4.1 }),
}

-- 临时测试：坐标缩小。比赛前关掉。
-- for _, p in pairs(Points) do
-- 	p.x = p.x * 0.5
-- 	p.y = p.y * 0.5
-- end

local function navigate(from, to, tolerance, keepalive)
	tolerance = tolerance or kRoughTolerance
	action:navigate(to)
	local distance = math.sqrt((to.x - from.x) ^ 2 + (to.y - from.y) ^ 2)
	local last_keepalive = clock:now()
	local timeout = request:wait_until {
		monitor = function()
			if keepalive ~= nil and clock:now() - last_keepalive >= kLocalMapIgnoreRefresh then
				keepalive()
				last_keepalive = clock:now()
			end
			return bb.condition.near(to, tolerance)
		end,
		timeout = 20 + distance / 2,
	}
	if timeout then
		action:fuck("navigate timeout, current x=" .. bb.user.x .. " y=" .. bb.user.y)
	end
	return not timeout
end

local function rough_navigate(from, to)
	return navigate(from, to, kRoughTolerance)
end

-- 钻狗洞：精确到达洞口 ->（上坡停小陀螺并原地对正；下坡保持小陀螺且不对正）-> 折叠云台
-- -> 忽略 local_map 导航到出口 -> 恢复并切回 attack。
-- 超时会由 C++ 侧 watchdog 兜底恢复 local_map，避免状态残留。
-- 期间置 bb.context.crossing，endpoint 据此推迟意图切换，避免中途取消导致云台停在折叠位。
local function cross_hole_impl(from, to, uphill)
	local function finish(success)
		action:switch_motion_mode("attack")
		bb.context.crossing = false
		return success
	end

	bb.context.crossing = true
	if uphill then
		action:switch_motion_mode("normal")
	else
		action:switch_motion_mode("attack")
	end

	if not action:navigate_until(from, kHoleTolerance, kHoleEntryTimeout) then
		action:fuck("failed to reach hole entry, current x=" .. bb.user.x .. " y=" .. bb.user.y)
		return finish(false)
	end
	action:cancel_target()

	if uphill then
		-- 底盘为正方形，blocking_align_chassis 会选择最近的 π/2 等价朝向。
		local world_yaw = math.atan(to.y - from.y, to.x - from.x)
		if not action:blocking_align_chassis(world_yaw) then
			action:fuck("failed to align chassis, current x=" .. bb.user.x .. " y=" .. bb.user.y)
			return finish(false)
		end
	end

	-- 云台没折到位就不进洞，否则会顶到洞顶
	if not action:blocking_set_gimbal_fold(true) then
		action:fuck("failed to fold gimbal, current x=" .. bb.user.x .. " y=" .. bb.user.y)
		action:blocking_set_gimbal_fold(false)
		return finish(false)
	end
	action:update_supercap_boost(true)

	if not action:set_local_map_ignored(true, kLocalMapIgnoreTimeout, kCrossSpeedScale) then
		action:fuck("failed to ignore local map, current x=" .. bb.user.x .. " y=" .. bb.user.y)
		action:blocking_set_gimbal_fold(false)
		action:update_supercap_boost(false)
		return finish(false)
	end

	-- 等待一个局部代价地图更新周期，确保障碍已被清除
	request:sleep(0.2)

	local function keepalive()
		if not action:set_local_map_ignored(true, kLocalMapIgnoreTimeout, kCrossSpeedScale) then
			action:fuck("lost local map ignore gate during crossing")
		end
	end

	local success = navigate(from, to, kHoleTolerance, keepalive)
	if not success then
		-- 超时时车可能仍在洞内：保持折叠并继续忽略 local_map，先回到较近的一端再展开
		local from_distance = (from.x - bb.user.x) ^ 2 + (from.y - bb.user.y) ^ 2
		local to_distance = (to.x - bb.user.x) ^ 2 + (to.y - bb.user.y) ^ 2
		local nearest = to_distance < from_distance and to or from
		action:warn("cross hole timeout, recover to " .. nearest.name)

		keepalive()
		local recovered = navigate(action:current_position(), nearest, kHoleTolerance, keepalive)
		action:set_local_map_ignored(false, 0, 1.0)
		action:update_supercap_boost(false)
		if not recovered then
			-- 仍可能卡在洞内：不展开云台，保持折叠交给调用方重试，下次 cross_hole 折叠会立即完成
			action:fuck(
				"failed to recover from hole, keep gimbal folded, current x=" .. bb.user.x .. " y=" .. bb.user.y
			)
			return finish(false)
		end
		-- 回到出口视为穿越成功；回到入口返回失败，由调用方重新对准洞口再钻
		success = nearest == to
	else
		action:set_local_map_ignored(false, 0, 1.0)
		action:update_supercap_boost(false)
	end

	-- 已确认在洞外；展开超时不影响穿越结果，请求保持为展开，云台会继续尝试
	if not action:blocking_set_gimbal_fold(false) then
		action:fuck("failed to unfold gimbal after crossing, current x=" .. bb.user.x .. " y=" .. bb.user.y)
	end

	return finish(success)
end

-- 上坡：不转小陀螺，对正后直上。
local function cross_hole(from, to)
	return cross_hole_impl(from, to, true)
end

-- 下坡：开启小陀螺，无需对正。
local function cross_hole_spin(from, to)
	return cross_hole_impl(from, to, false)
end

-- ==================== rough_navigate ====================

-- 出击：kBegin -> kHoleBegin -> 狗洞 -> kHoleEnd -> 1 号点
Map:connect(Points.kBegin, Points.kHoleBegin) { rough_navigate, rough_navigate }
-- 狗洞：正向为上坡，反向为下坡
Map:connect_ignore_local_map(Points.kHoleBegin, Points.kHoleEnd) { cross_hole, cross_hole_spin }
Map:connect(Points.kHoleEnd, Points.kPatrol1) { rough_navigate, rough_navigate }

-- 中央控制区巡逻：1 -> 2 -> 3 -> 4 -> 1（顺时针）
Map:connect(Points.kPatrol1, Points.kPatrol2) { rough_navigate, rough_navigate }
Map:connect(Points.kPatrol2, Points.kPatrol3) { rough_navigate, rough_navigate }
Map:connect(Points.kPatrol3, Points.kPatrol4) { rough_navigate, rough_navigate }
Map:connect(Points.kPatrol4, Points.kPatrol1) { rough_navigate, rough_navigate }

-- 南侧撤退通道：4 号点 -> kEscape -> kBegin（补给按最短距离选路，近狗洞时走洞，南侧时走此路）
Map:connect(Points.kPatrol4, Points.kEscape1) { rough_navigate, rough_navigate }
Map:connect(Points.kEscape1, Points.kEscape2) { rough_navigate, rough_navigate }
Map:connect(Points.kEscape2, Points.kBegin) { rough_navigate, rough_navigate }

bb.context.current = Points.kBegin

return {
	map = Map,
	points = Points,
}
