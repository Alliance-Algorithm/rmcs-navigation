local action = require("action")
local ascii = require("util.ascii_art")
local clock = require("util.clock")
local order = require("util.order")

local MapHole = require("map.hole")
local Map, Points = MapHole.map, MapHole.points

local Scheduler = require("util.scheduler")
local scheduler = Scheduler.new()
local request = Scheduler.request

local kTasks = {
	robot_status = require("task.robot_status"),
}

---
--- Export Context
---

blackboard = require("blackboard").singleton()

on_init = function()
	action:bind(scheduler)
	action:info(ascii.banner)
	action:info("地洞穿越测试......")

	clock:reset(blackboard.meta.timestamp)
	action:update_enable_control(false)

	local train_started = false

	local intent_handler = nil
	local intent = function()
		blackboard.context.current = Points.kOrigin

		local kPoints = {
			Points.kOrigin,
			Points.kHole1Begin,
			Points.kHole1End,
			Points.kHole2Begin,
			Points.kHole2End,
			-- Points.kEnd,
		}
		while true do
			for _, point in ipairs(kPoints) do
				action:gimbal_suspend()
				-- action:cruise_slow_scan()

				if not action:follow_path(Map, point, { merge = false }) then
					action:fuck("Failed to follow path, return")
					return
				end

				action:gimbal_scan(0, 0)
				request:sleep(1)
			end
		end
	end

	local toggle_train = function()
		if train_started then
			action:info("导航关闭")
			train_started = false

			-- 先取消过洞任务，避免清理期间继续续期或重新开启加速。
			if intent_handler ~= nil then
				intent_handler.cancel()
				intent_handler = nil
			end
			blackboard.context.crossing = false

			action:switch_motion_mode("normal")
			action:gimbal_suspend()

			request:sleep(0.5)
			action:update_enable_control(false)
			action:switch_topic_forward(false)

			action:update_supercap_boost(false)
			action:set_local_map_ignored(false, 0, 1.0)
			action:blocking_set_gimbal_fold(false)
			action:stop_navigation()
		else
			action:info("导航启动")

			action:restart_navigation {
				global_map = "hole",
				launch_livox = true,
				launch_odin1 = false,
				use_sim_time = false,
			}

			request:sleep(5)
			action:relocalize()
			request:sleep(4)

			action:update_enable_control(true)
			action:switch_topic_forward(true)
			-- action:switch_motion_mode("attack")
			action:gimbal_suspend()

			intent_handler = scheduler:append_task(intent)

			train_started = true
		end
	end

	scheduler:append_task(kTasks.robot_status)
	scheduler:append_task(function()
		while true do
			local position = action:current_position()
			action:info(string.format("当前坐标: x=%.3f, y=%.3f", position.x, position.y))
			request:sleep(1)
		end
	end)
	scheduler:append_task(function()
		local switch_order = order.new(blackboard.getter.rswitch, 1)
		switch_order:on({ "MIDDLE", "UP", "MIDDLE" }, toggle_train)

		while true do
			switch_order:spin()
			request:yield()
		end
	end)
end

on_tick = function()
	clock:update(blackboard.meta.timestamp)
	scheduler:spin_once()
end

on_exit = function()
	action:stop_navigation()
end
