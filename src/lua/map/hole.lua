local Map = require("map.core").new("hole")
local action = require("action")
local clock = require("util.clock")
local request = require("util.scheduler").request
local bb = require("blackboard").singleton()

local kLocalMapIgnoreTimeout = 5 -- 秒，忽略 local_map 的看门狗超时
local kLocalMapIgnoreRefresh = 2 -- 秒，跨越期间刷新看门狗超时的周期
local kCrossSpeedScale = 1.5 -- 忽略局部地图穿越时的导航速度增益
local kNavigateTolerance = 0.15 -- 米，到达容差；洞口需精确停在全局地图的合法格内
local kHoleEntryTimeout = 5 -- 秒，精确到达狗洞入口的时限

local Points = {
	kOrigin = Map:point("kOrigin", { x = 0.8, y = 3.7 }),
	kHole1Begin = Map:point("kHole1Begin", { x = 4.3, y = 3.55 }),
	kHole1End = Map:point("kHole1End", { x = 4.3, y = 2.1 }),
	kHole2Begin = Map:point("kHole2Begin", { x = 7.6, y = 2.1 }),
	kHole2End = Map:point("kHole2End", { x = 9.8, y = 2.12 }),
	kEnd = Map:point("kEnd", { x = 9.9, y = 2.4 }),
}

local function navigate(from, to, keepalive)
	action:navigate(to)
	action:info("navigate to " .. to.x .. ", " .. to.y)
	local distance = math.sqrt((to.x - from.x) ^ 2 + (to.y - from.y) ^ 2)
	local last_keepalive = clock:now()
	local timeout = request:wait_until {
		monitor = function()
			if keepalive ~= nil and clock:now() - last_keepalive >= kLocalMapIgnoreRefresh then
				keepalive()
				last_keepalive = clock:now()
			end
			return bb.condition.near(to, kNavigateTolerance)
		end,
		timeout = 20 + distance / 2,
	}
	if timeout then
		action:fuck("navigate timeout, current x=" .. bb.user.x .. " y=" .. bb.user.y)
		action:cancel_target()
	end
	return not timeout
end

-- 钻狗洞：精确到达洞口 ->（上坡停小陀螺并原地对正；下坡保持小陀螺且不对正）-> 折叠云台
-- -> 忽略 local_map 导航到出口 -> 恢复并切回 attack。
-- 超时会由 C++ 侧 watchdog 兜底恢复 local_map，避免状态残留。
-- 期间置 bb.context.crossing，供 endpoint 推迟意图切换；手动停止时由 endpoint 清理。
local function cross_ignore_local_map_impl(from, to, uphill)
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

	if not action:navigate_until(from, kNavigateTolerance, kHoleEntryTimeout) then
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

	local success = navigate(from, to, keepalive)
	if not success then
		-- 超时时车可能仍在洞内：保持折叠并继续忽略 local_map，先回到较近的一端再展开
		local from_distance = (from.x - bb.user.x) ^ 2 + (from.y - bb.user.y) ^ 2
		local to_distance = (to.x - bb.user.x) ^ 2 + (to.y - bb.user.y) ^ 2
		local nearest = to_distance < from_distance and to or from
		action:warn("cross hole timeout, recover to " .. nearest.name)

		keepalive()
		local recovered = navigate(action:current_position(), nearest, keepalive)
		action:set_local_map_ignored(false, 0, 1.0)
		action:update_supercap_boost(false)
		if not recovered then
			-- 仍可能卡在洞内：不展开云台，保持折叠交给调用方重试，下次过洞折叠会立即完成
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
local function cross_ignore_local_map(from, to)
	return cross_ignore_local_map_impl(from, to, true)
end

-- 下坡：开启小陀螺，无需对正。
local function cross_ignore_local_map_spin(from, to)
	return cross_ignore_local_map_impl(from, to, false)
end


Map:connect(Points.kOrigin, Points.kHole1Begin) { navigate, navigate }
-- 一号洞：正向为上坡，反向为下坡
Map:connect_ignore_local_map(Points.kHole1Begin, Points.kHole1End) {
	cross_ignore_local_map,
	cross_ignore_local_map_spin,
}
Map:connect(Points.kHole1End, Points.kHole2Begin) { navigate, navigate }
-- 二号洞：正向为下坡，反向为上坡
Map:connect_ignore_local_map(Points.kHole2Begin, Points.kHole2End) {
	cross_ignore_local_map_spin,
	cross_ignore_local_map,
}
Map:connect(Points.kHole2End, Points.kEnd) { navigate, navigate }

return {
	map = Map,
	points = Points,
	cross_ignore_local_map = cross_ignore_local_map,
	cross_ignore_local_map_spin = cross_ignore_local_map_spin,
}
