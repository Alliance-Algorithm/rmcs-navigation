local util = require("util.math")
local api = require("api")
local request = require("util.scheduler").request
local maths = require("util.math")
local clock = require("util.clock")
local bb = require("blackboard").singleton()

local NaN = 0 / 0
local kYtPerRad = 1.5
local kPtPerRad = 2.2
local kGimbalFree = 2.2250738585072014e-308

local kMaxDwellExtend = 5 -- 静止扫描被自瞄接管时，最多补时的周期数

local kCruiseSlowScanSpeed = 3.2 -- 秒/弧度，赶路慢扫
local kCruiseFastScanSpeed = 1.0 -- 秒/弧度，顶点快扫

local kTunnelTargetTolerance = 0.1 -- 隧道穿越到达目标 xy 容差（米）
local kChassisAlignTimeout = 6.0 -- 秒，底盘对正看门狗超时（应大于 C++ 侧 align timeout）
local kChassisFacePeriod = math.pi / 2 -- 正方形底盘允许任意面朝向目标

local kGimbalFoldStateUnfold = 0
local kGimbalFoldStateFolded = 3
local kGimbalFoldTimeout = 5.0 -- 秒，云台折叠/展开超时

local action = {
	last_enable = false,
	target = {
		x = NaN,
		y = NaN,
	},
	gimbal = {
		mode = "",
		y1 = 0.,
		y2 = 0,
		p1 = 0 + 0.3,
		p2 = 0 - 0.3,

		nod_count = 0,

		yt_per_rad = kYtPerRad,
		pt_per_rad = kPtPerRad,

		suspend_timeline = 0,

		full_scan_start = 0,
		full_scan_stamp = 0,
	},
	climb = {
		up = false,
	},
}

--- 绑定 action 的后台任务。
--- @param scheduler Scheduler
function action:bind(scheduler)
	scheduler:append_task(function()
		local context = self.gimbal

		while true do
			local timestamp = clock:now()
			if context.mode == "free" then
				api.update_gimbal_direction(kGimbalFree, kGimbalFree)
				self.gimbal.full_scan_start = bb.user.yaw
				self.gimbal.full_scan_stamp = clock:now()
			elseif context.mode == "suspended" or timestamp < self.gimbal.suspend_timeline then
				api.update_gimbal_direction(0 / 0, 0 / 0)
				self.gimbal.full_scan_start = bb.user.yaw
				self.gimbal.full_scan_stamp = clock:now()
			else -- Need Yaw Pitch Control
				local yaw, pitch
				if context.mode == "scanning" then
					local yt, pt
					if context.y1 == 0 and context.y2 == 0 then
						yt = 2 * math.pi * self.gimbal.yt_per_rad
					else
						yt = math.abs(context.y1 - context.y2) * self.gimbal.yt_per_rad
					end

					pt = math.abs(context.p1 - context.p2) * self.gimbal.pt_per_rad

					yaw, pitch = maths.scanning_signal {
						timestamp = timestamp - context.full_scan_stamp,
						yt = yt,
						y1 = context.y1,
						y2 = context.y2,
						pt = pt,
						p1 = context.p1,
						p2 = context.p2,
					}
					yaw = yaw + context.full_scan_start
				elseif context.mode == "toward" then
					yaw = context.y1
					pitch = context.p1
				end

				local nod_count = self.gimbal.nod_count
				if nod_count > 0 then
					yaw = 0 / 0

					pitch = 0 + 0.3
					api.update_gimbal_direction(yaw, pitch)
					request:sleep(0.3)

					pitch = 0 - 0.3
					api.update_gimbal_direction(yaw, pitch)
					request:sleep(0.3)

					pitch = 0
					api.update_gimbal_direction(yaw, pitch)
					self.gimbal.nod_count = nod_count - 1
				end

				api.update_gimbal_direction(yaw, pitch)
			end
			request:yield()
		end
	end)

	--- 定期重发当前导航目标，避免导航链路在规划失败或短暂中断后停滞；
	scheduler:append_task(function()
		while true do
			local x = self.target.x
			local y = self.target.y
			if not util.check_nan(x, y) then
				api.send_target(x, y)
			end
			request:sleep(2.0)
		end
	end)

	--- 在目标切换时立即发送一次，减少等待下一个周期重发的延迟。
	scheduler:append_task(function()
		local last = { x = NaN, y = NaN }
		while true do
			local x = self.target.x
			local y = self.target.y

			if x ~= last.x or y ~= last.y then
				if not util.check_nan(x, y) then
					api.send_target(x, y)
				end
			end

			last = { x = x, y = y }
			request:yield()
		end
	end)
end

--- @param enable boolean
function action:update_enable_control(enable)
	api.update_enable_control(enable)

	if enable == true and self.last_enable ~= true then
		self.gimbal.full_scan_start = bb.user.yaw
		self.gimbal.full_scan_stamp = clock:now()
	end
	self.last_enable = enable
end

function action:switch_topic_forward(enable)
	api.switch_topic_forward(enable)
end

--- 临时让导航忽略 local_map。
--- @param ignored boolean true 表示忽略，false 表示恢复
--- @param timeout number ignored=true 时的自动恢复超时时间（秒），必须大于 0
--- @param speed_scale number 忽略期间的速度缩放，1.0 表示不变，范围 (0, 1.5]
--- @return boolean success
function action:set_local_map_ignored(ignored, timeout, speed_scale)
	return api.set_local_map_ignored(ignored, timeout, speed_scale)
end

function action:info(message)
	api.info(message)
end

function action:warn(message)
	api.warn(message)
end

function action:fuck(message)
	api.fuck(message)
end

function action:gimbal_scan(y1, y2)
	action:info("Set gimbal to scanning mode")
	self.gimbal.mode = "scanning"
	self.gimbal.y1 = y1
	self.gimbal.y2 = y2
	self.gimbal.p1 = 0 + 0.3
	self.gimbal.p2 = 0 - 0.3
end

--- 静止停留扫描：周期内每秒轮询，期间出现过自瞄接管则补一个完整周期。
--- @param interval number 单个停留周期（秒）
function action:dwell_scan(interval)
	local extend = 0
	repeat
		local deadline = clock:now() + interval
		local interrupted = false
		while true do
			request:sleep(1)
			if bb.autoaim.should_control then
				interrupted = true
			end
			if clock:now() >= deadline then
				break
			end
		end
		if not interrupted then
			break
		end
		extend = extend + 1
		action:info("扫描期间自瞄接管，延长停留 (" .. extend .. "/" .. kMaxDwellExtend .. ")")
	until extend >= kMaxDwellExtend
end

--- 赶路慢扫：云台全圆慢扫（yt/pt 显式设置）
function action:cruise_slow_scan()
	action:set_gimbal_yt(kCruiseSlowScanSpeed)
	action:set_gimbal_pt(kPtPerRad)
	action:gimbal_scan(0, 0)
end

--- 顶点快扫：云台全圆快扫（yt/pt 显式设置）
function action:cruise_fast_scan()
	action:set_gimbal_yt(kCruiseFastScanSpeed)
	action:set_gimbal_pt(kPtPerRad)
	action:gimbal_scan(0, 0)
end

function action:gimbal_toward(yaw, pitch)
	action:info("Set gimbal to toward mode")
	self.gimbal.mode = "toward"
	self.gimbal.y1 = yaw
	self.gimbal.y2 = yaw
	self.gimbal.p1 = pitch
	self.gimbal.p2 = pitch
end

function action:gimbal_free()
	action:info("Set gimbal to free mode")
	self.gimbal.mode = "free"
end

function action:gimbal_suspend()
	action:info("Set gimbal to suspended mode")
	self.gimbal.mode = "suspended"
end

-- @param interval number
function action:gimbal_suspend_during(interval)
	self.gimbal.suspend_timeline = clock:now() + interval
end

--- @param times integer
function action:gimbal_nod(times)
	action:info("gimbal nod " .. times .. " times")
	self.gimbal.nod_count = self.gimbal.nod_count + times
end

--- @param t number
function action:set_gimbal_pt(t)
	self.gimbal.pt_per_rad = t
end

--- @param t number
function action:set_gimbal_yt(t)
	self.gimbal.yt_per_rad = t
end

function action:reset_gimbal_speed()
	self.gimbal.pt_per_rad = kPtPerRad
	self.gimbal.yt_per_rad = kYtPerRad
end

--- @param mode "normal" | "attack" | "slope"
function action:switch_motion_mode(mode)
	api.switch_motion_mode(mode)
end

--- @param yes boolean
function action:update_under_attack(yes)
	api.update_under_attack(yes)
end

--- @param enable boolean
function action:update_supercap_boost(enable)
	api.update_supercap_boost(enable)
end

--- @param enable boolean
function action:update_track_rune(enable)
	api.update_track_rune(enable)
end

--- @param enable boolean
function action:update_track_building_only(enable)
	action:info(string.format("[Action] 仅跟踪建筑模式: %s", enable and "开启" or "关闭"))
	api.update_track_building_only(enable)
end

--- @param enable boolean
function action:set_automatic_resurrection(enable)
	action:info(string.format("[Action] 设置自动复活为: %s", enable and "开启" or "关闭"))
	api.set_automatic_resurrection(enable)
end

--- 触发一次重定位，红/蓝方由 referee robot_id 自动派生；
--- 服务未就绪或 robot_id 未知时本次调用被丢弃并打 WARN，不抛错。
function action:relocalize()
	action:info("[Action] 触发重定位...")
	api.relocalize()
end

--- @param config { launch_livox: boolean, launch_odin1: boolean, global_map: string, use_sim_time: boolean }
function action:restart_navigation(config)
	action:info("[Action] 正在启动导航堆栈(" .. config.global_map .. ")...")
	self.target = { x = NaN, y = NaN }
	self.climb.up = false
	bb.context.crossing = false
	bb.user.x, bb.user.y, bb.user.yaw = NaN, NaN, NaN
	api.reset_navigation_state()

	return api.restart_navigation(config)
end

function action:stop_navigation()
	api.stop_navigation()
end

function action:toggle_record()
	return api.toggle_record()
end

function action:start_record()
	action:info("[Action] 开始录制...")
	return api.start_record()
end

function action:finish_record()
	action:info("[Action] 结束录制并开始建图...")
	return api.finish_record()
end

function action:abort_record()
	action:info("[Action] 中断录制...")
	return api.abort_record()
end

--- @param world_yaw number 台阶方向，world 系 XY yaw。
--- @param is_climb boolean true 上台阶，false 下台阶。
--- @return boolean success
function action:blocking_cross_step(world_yaw, is_climb)
	self.climb.up = is_climb
	api.set_climb_switch(is_climb)
	api.set_climb_direction(world_yaw)
	request:yield()

	while true do
		local status = api.get_climb_status()
		if status == 1.0 or status == -1.0 then
			api.set_climb_direction(NaN)
			return status == 1.0
		end
		request:yield()
	end
end

--- 折叠或展开云台，阻塞直到到达目标姿态或超时。
--- 超时后不撤回请求，云台仍会继续尝试到达目标姿态。
--- @param folded boolean true 折叠，false 展开
--- @return boolean success 是否在超时前到达目标姿态
function action:blocking_set_gimbal_fold(folded)
	action:info(folded and "Set gimbal to folded pose" or "Set gimbal to unfolded pose")
	api.set_gimbal_fold(folded)

	local target = folded and kGimbalFoldStateFolded or kGimbalFoldStateUnfold
	request:yield()
	request:wait_until {
		monitor = function()
			return api.get_gimbal_fold_state() == target
		end,
		timeout = kGimbalFoldTimeout,
	}
	-- 直接以状态判定结果，不依赖 wait_until 的超时返回值
	local state = api.get_gimbal_fold_state()
	if state ~= target then
		action:warn("Gimbal fold timeout, folded=" .. tostring(folded) .. " state=" .. tostring(state))
		return false
	end
	return true
end

--- 原地将底盘对正到 world 系目标 yaw，阻塞直到完成或超时。
--- 正方形底盘任意面朝向目标均可，自动选择最近的 π/2 等价朝向，最大旋转 π/4。
--- @param world_yaw number world 系目标朝向（弧度）
--- @return boolean success
function action:blocking_align_chassis(world_yaw)
	if util.check_nan(world_yaw, bb.user.yaw) then
		action:warn(
			"Invalid chassis align yaw, world_yaw="
				.. tostring(world_yaw)
				.. " user_yaw="
				.. tostring(bb.user.yaw)
		)
		return false
	end

	local align_yaw = world_yaw
		+ math.floor((bb.user.yaw - world_yaw) / kChassisFacePeriod + 0.5) * kChassisFacePeriod

	action:info("Align chassis toward world yaw " .. align_yaw .. " (request " .. world_yaw .. ")")
	api.set_chassis_align(align_yaw)
	request:yield()

	local timeout = request:wait_until {
		monitor = function()
			local status = api.get_chassis_align_status()
			return status == 1.0 or status == -1.0
		end,
		timeout = kChassisAlignTimeout,
	}

	local status = api.get_chassis_align_status()
	api.set_chassis_align(0 / 0)
	-- 让 C++ 侧至少看到一次取消，确保下一次对正仍能重新触发。
	request:yield()
	return not timeout and status == 1.0
end

--- 折叠云台穿越隧道：前进恒定时间后自动展开云台，阻塞直到完成；
--- 到达目标 xy 容差内时提前结束驱动，仍等待云台展开完成。
--- @param world_yaw number 隧道方向的 world yaw
--- @param target { x: number, y: number } 隧道出口目标点
--- @param mode "up" | "down" | "plain" 选择隧道参数组
--- @return boolean success
function action:blocking_cross_tunnel(world_yaw, target, mode)
	if mode ~= "up" and mode ~= "down" and mode ~= "plain" then
		error("invalid tunnel mode: " .. tostring(mode))
	end

	action:info("Cross tunnel toward world yaw " .. world_yaw .. ", mode " .. mode)
	api.set_tunnel_mode(mode)
	api.set_tunnel_finish(false)
	api.set_tunnel_direction(world_yaw)
	request:yield()

	local finish_requested = false
	while true do
		local status = api.get_tunnel_status()
		if status == 1.0 or status == -1.0 then
			api.set_tunnel_direction(NaN)
			api.set_tunnel_finish(false)
			return status == 1.0
		end

		if not finish_requested and bb.condition.near(target, kTunnelTargetTolerance) then
			action:info("Tunnel target reached, request finish")
			api.set_tunnel_finish(true)
			finish_requested = true
		end
		request:yield()
	end
end

--- 获取当前机器人坐标
--- @return { x: number, y: number }
function action:current_position()
	return { x = bb.user.x, y = bb.user.y }
end

--- @param position {x: number, y: number}
function action:navigate(position)
	action:info("navigate to " .. position.x .. ", " .. position.y)

	local x = position.x
	local y = position.y
	if util.check_nan(x, y) then
		return
	end

	self.target = position
end

--- 导航到指定位置并等待到达
--- @param position { x: number, y: number }
--- @param tolerance number
--- @param timeout number
--- @return boolean success 是否在超时前到达
function action:navigate_until(position, tolerance, timeout)
	action:navigate(position)
	local is_timeout = request:wait_until {
		monitor = function()
			return bb.condition.near(position, tolerance)
		end,
		timeout = timeout,
	}
	return not is_timeout
end

--- 沿地图边执行到目标点，逐条腿推进 bb.context.current
--- @param map Map
--- @param target MapPoint
--- @param opts? { merge?: boolean, metric?: "hop" | "distance", check?: fun(): boolean }
---   merge 传 false 时逐条边执行，默认合并连续普通边为一条腿
---   metric 传 "distance" 时按边直线距离之和最短选路，默认 "hop" 按边数最少选路
---   check 每完成一条腿后调用；返回 true 表示提前结束（视为成功）
--- @return boolean success
--- @return boolean interrupted
function action:follow_path(map, target, opts)
	if opts == nil then
		opts = {}
	end

	for index, leg in ipairs(map:search(bb.context.current, target, { merge = opts.merge, metric = opts.metric })) do
		action:info("Execute path task: " .. index .. " " .. leg.begin_name .. " -> " .. leg.final_name)
		if not leg.run() then
			action:warn("路径任务失败，返回 " .. bb.context.current.name .. " 重试")
			return false, false
		end
		bb.context.current = leg.final_point
		if opts.check ~= nil and opts.check() then
			return true, true
		end
	end
	return true, false
end

function action:cancel_target()
	action:info("cancel navigation target")
	self.target = { x = NaN, y = NaN }
	api.cancel_target()
end

return action
