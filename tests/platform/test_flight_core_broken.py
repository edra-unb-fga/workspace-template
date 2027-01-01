"""Tests of the tests: a core with one realistic mistake must fail the test that is there for it."""

import importlib.util
from functools import partial

import flight_random
import flight_world
import pytest
import test_flight_core_rules as rules
import test_flight_core_table as table
from flight_world import ft

Phase = ft.Phase


def cell(event, phase):
    return partial(table.check_cell, event, phase, next(word for e, p, word in table.CELLS if (e, p) == (event, phase)))


# What is wrong: (the right code, the broken code, the test that must notice).
BROKEN = {
    'a failsafe that keeps Offboard is not a takeover': (
        'if in_our_mode and not s.failsafe:',
        'if in_our_mode:',
        partial(table.test_who_took_over, {'failsafe': True}, ft.Code.PX4_FAILSAFE),
    ),
    'the heartbeat goes on while PX4 lands': (
        'braking = isinstance(state, Landing) and state.stop.until is not None',
        'braking = isinstance(state, Landing)',
        rules.test_a_landing_is_asked_once_and_then_the_adapter_only_watches,
    ),
    'the landing is asked again half a second later': (
        'isinstance(state, Landing) and state.asked_at is None and stop',
        'isinstance(state, Landing) and (state.asked_at is None or self.now - state.asked_at >= 0.5) and stop',
        rules.test_a_landing_is_asked_once_and_then_the_adapter_only_watches,
    ),
    'the landing is asked with an old status': (
        'if self._age(self.status) < self.numbers.status_max_age_to_land and',
        'if',
        partial(rules.test_a_landing_is_only_asked_with_a_fresh_status, 1.1, False),
    ),
    'the landing does not brake first': (
        'return Stop(self._stopping_point(), self.now + self.numbers.brake_limit)',
        'return Stop(self._stopping_point(), self.now)',
        rules.test_wind_can_delay_a_landing_but_not_prevent_it,
    ),
    'a mode chosen on the ground is ignored': (
        'self.mode_chosen = chosen and not new.armed',
        'self.mode_chosen = False',
        partial(rules.test_a_mode_chosen_on_the_ground_ends_the_mission, 'between two flights', rules.POSITION_MODE),
    ),
    'the mode from before the mission counts as chosen': (
        'not in (old.selected_mode, Nav.OFFBOARD, Nav.LAND)',
        'not in (Nav.OFFBOARD, Nav.LAND)',
        rules.test_a_switch_that_never_moves_and_px4s_own_changes_do_not_end_a_mission,
    ),
    'after a start it does not wait': (
        'return safe and min(self.now - state.down_since[0], self.real - state.down_since[1]) >= state.quiet_for',
        'return safe',
        rules.test_after_a_start_the_adapter_is_silent_until_five_quiet_seconds,
    ),
    '"disarmed" is believed before PX4 reported armed': (
        'return safe and isinstance(self.flight, Over)',
        'return safe',
        table.test_disarmed_is_old_news_until_px4_has_reported_armed,
    ),
    'a landing is over while the arm command is still on its way': (
        'return safe and not isinstance(self.flight, Asked)',
        'return safe',
        partial(rules.check_arm_on_its_way, 'end', 'armed'),
    ),
    'an open arm command is forgotten after a while': (
        'if isinstance(self.flight, Asked):\n            return OLD',
        'if isinstance(self.flight, Asked) and self.now - self.flight.sent_at < 20:\n            return OLD',
        rules.test_an_open_arm_command_is_settled_by_an_answered_disarm,
    ),
    'a pilot who arms settles our arm command': (
        'flight.others = True',
        'self.flight = Over()',
        partial(rules.test_a_pilot_who_arms_does_not_settle_our_arm_command, True, rules.STICK),
    ),
    'a ground station that arms settles our arm command': (
        'or not by_command or status.selected_mode != Nav.OFFBOARD:',
        'or not by_command:',
        partial(rules.test_a_pilot_who_arms_does_not_settle_our_arm_command, True, rules.COMMAND),
    ),
    'a disarm is sent after a pilot was involved': (
        'and not self._data_lost() and not self.flight.others:',
        'and not self._data_lost():',
        partial(rules.test_a_pilot_who_arms_does_not_settle_our_arm_command, True, rules.STICK),
    ),
    'each request to begin causes a disarm at once': (
        ' and self.now >= flight.disarm_due',
        '',
        rules.test_each_request_causes_one_disarm_and_no_more_than_one_a_second,
    ),
    'a disarm is sent while an accepted one waits for its reports': (
        'if flight.disarm_accepted is None and self.now',
        'if self.now',
        rules.test_an_accepted_disarm_is_the_last_one,
    ),
    'a status that comes last proves nothing': (
        'self._see_owner(item)\n                self._settle_arm()',
        'self._see_owner(item)',
        partial(rules.test_whichever_report_comes_last_completes_the_proof, 'status'),
    ),
    'the proof waits for the next tick': (
        'self.landed = item\n                self._settle_arm()',
        'self.landed = item',
        rules.test_an_accepted_disarm_is_the_last_one,
    ),
    'a flight that no status showed is overlooked': (
        'self.stepped_in = changed and',
        'self.stepped_in = False and',
        partial(rules.test_a_flight_of_somebody_else_shows_after_it_has_ended, Phase.TAKING_OFF),
    ),
    'only another reason for arming counts': (
        'changed = (new.arm_reason, new.disarm_reason) != before',
        'changed = new.arm_reason != old.arm_reason',
        rules.test_another_end_of_the_same_kind_of_flight_shows_a_new_flight,
    ),
    'reasons from before the mission count': (
        'changed = (new.arm_reason, new.disarm_reason) != before',
        'changed = True',
        rules.test_old_reasons_that_do_not_change_mean_nothing,
    ),
    'our arm command explains any end': (
        'new.arm_reason in COMMANDS and our_end',
        'new.arm_reason in COMMANDS',
        partial(
            rules.test_a_pilot_who_switches_our_flight_off_before_any_armed_status_has_taken_over,
            False,
            False,
            rules.RADIO,
            ft.Code.PILOT_TOOK_OVER,
        ),
    ),
    'a command is always ours': (
        'explained = isinstance(flight, Asked | Ours) and',
        'explained = True and',
        partial(rules.test_with_nothing_of_ours_open_a_command_is_somebody_elses, Phase.WAITING, rules.LANDING),
    ),
    'a command after our own flight is ours too': (
        'explained = isinstance(flight, Asked | Ours) and',
        'explained = isinstance(flight, Asked | Ours | Over) and',
        partial(rules.test_a_flight_of_somebody_else_shows_after_one_of_ours, rules.COMMAND, ft.Code.TAKEN_OVER),
    ),
    'a disarm command that we never sent is ours': (
        'or (we_disarmed and new.disarm_reason in COMMANDS)',
        'or new.disarm_reason in COMMANDS',
        partial(
            rules.test_a_pilot_who_switches_our_flight_off_before_any_armed_status_has_taken_over,
            False,
            False,
            rules.COMMAND,
            ft.Code.TAKEN_OVER,
        ),
    ),
    'an open arm command explains a flight that a pilot armed': (
        'and new.arm_reason in COMMANDS and our_end',
        'and our_end',
        partial(rules.test_a_pilots_flight_is_not_ours_however_it_ended, rules.LANDING),
    ),
    'only another reason for disarming counts': (
        'changed = (new.arm_reason, new.disarm_reason) != before',
        'changed = new.disarm_reason != before[1]',
        partial(rules.test_a_flight_of_somebody_else_shows_after_one_of_ours, rules.RADIO, ft.Code.PILOT_TOOK_OVER),
    ),
    'a restart of PX4 alone is a flight': (
        '!= before and new.arm_reason != 0',
        '!= (old.arm_reason, old.disarm_reason)',
        rules.test_a_restart_of_px4_alone_is_nobodys_flight,
    ),
    'reasons from before a restart of PX4 still count': (
        'before = (0, 0)',
        'pass',
        partial(rules.test_a_flight_after_px4_started_again_shows_also_when_it_looks_like_the_one_before, True),
    ),
    'the quiet time goes on after a flight that no status showed': (
        'elif state.down_since is None or self.stepped_in:',
        'elif state.down_since is None:',
        partial(rules.test_a_flight_during_the_quiet_time_starts_it_again_also_when_no_status_showed_it, rules.RADIO),
    ),
    'an armed status with the stamp of the command is not ours': (
        'and flight.after < math.inf:',
        'and status.stamp > flight.after:',
        partial(rules.test_our_own_armed_status_may_carry_the_stamp_of_the_command, 0.0),
    ),
    'an armed status after the clock ran backwards closes the arm command': (
        'elif not flight.others and flight.after < math.inf:',
        'elif not flight.others:',
        rules.test_an_armed_status_after_the_clock_ran_backwards_leaves_the_arm_command_open,
    ),
    'a refusal with the stamp of the command is ignored': (
        'refused and ack.stamp >= flight.after:',
        'refused and ack.stamp > flight.after:',
        partial(rules.test_a_refusal_may_carry_the_stamp_of_the_command, 1),
    ),
    'somebody who selects Offboard later settles our arm command': (
        'elif not flight.others and flight.after < math.inf:',
        'elif flight.after < math.inf:',
        rules.test_somebody_elses_flight_never_settles_our_arm_command,
    ),
    'a restart of PX4 goes unnoticed': (
        'if new.boot != old.boot:',
        'if False:',
        partial(rules.test_a_restart_of_px4_ends_the_mission, Phase.WAITING, 0.9),
    ),
    'a restart of PX4 is guessed from the time of its mode': (
        'if new.boot != old.boot:',
        'if new.mode_since < old.mode_since:',
        rules.test_a_restart_of_px4_shows_though_the_last_status_before_it_was_lost,
    ),
    'the position of the old PX4 counts for the new one': (
        'self.landed = self.position = self.battery = self.resets = None\n',
        'self.landed = self.battery = self.resets = None\n',
        rules.test_nothing_the_old_px4_said_counts_for_the_new_one,
    ),
    'the landed report of the old PX4 counts for the new one': (
        'self.landed = self.position = self.battery = self.resets = None\n',
        'self.position = self.battery = self.resets = None\n',
        rules.test_nothing_the_old_px4_said_counts_for_the_new_one,
    ),
    'both movements of a sloped leg fly at their limit': (
        '*self._fitted_speeds(state), state.speeds[2]',
        'state.speeds',
        partial(rules.test_on_a_sloped_leg_both_movements_end_together, 12.0, 5.0, {}, (2.0, 0.83)),
    ),
    'the speeds are fitted to the way from where the mission began': (
        'x, y, z = sub(state.target, self._here())',
        'x, y, z = state.target',
        rules.test_the_speeds_fit_again_after_a_small_jump_and_when_the_goal_is_replaced,
    ),
    'a level leg gets no speed for its height': (
        'min(top, max(speed, SLOWEST))',
        'min(top, speed)',
        partial(rules.test_a_leg_that_is_almost_level_or_almost_vertical_never_gets_a_speed_of_zero, 20.0, 0.005),
    ),
    'a button on the radio counts as a command': (
        'COMMANDS = (Why.COMMAND_INTERNAL, Why.COMMAND_EXTERNAL)',
        'COMMANDS = (Why.COMMAND_INTERNAL, Why.COMMAND_EXTERNAL, Why.RC_BUTTON)',
        partial(rules.test_only_a_command_can_make_it_ours, 'nothing', 13),
    ),
    'a new arming from inside PX4 goes unnoticed': (
        'and status.armed_since == flight.armed_since)',
        'and (status.armed_since == flight.armed_since or status.arm_reason == Why.COMMAND_INTERNAL))',
        partial(rules.test_an_arming_by_somebody_else_that_hides_a_disarm_is_a_takeover, Phase.MOVING, 3),
    ),
    'whoever arms in Offboard, the flight is ours': (
        'self.flight, status.arm_reason in COMMANDS',
        'self.flight, True',
        partial(rules.test_only_a_command_can_make_it_ours, 'land', rules.RADIO),
    ),
    'a disarm between two reports goes unnoticed': (
        'if not (status.armed and by_command and status.armed_since == flight.armed_since):',
        'if not status.armed:',
        partial(rules.test_an_arming_by_somebody_else_that_hides_a_disarm_is_a_takeover, Phase.MOVING, rules.RADIO),
    ),
    'a new arming by a ground station goes unnoticed': (
        'by_command and status.armed_since == flight.armed_since):',
        'by_command):',
        partial(rules.test_an_arming_by_somebody_else_that_hides_a_disarm_is_a_takeover, Phase.MOVING, rules.COMMAND),
    ),
    'a pilot who gives Offboard back between two reports goes unnoticed': (
        's.nav == Nav.OFFBOARD and s.mode_since == self.flight.mode_since',
        's.nav == Nav.OFFBOARD',
        partial(rules.test_a_pilot_who_gives_offboard_back_unseen_has_still_taken_over, Phase.MOVING),
    ),
    'a pilot who gives Offboard back before the armed status goes unnoticed': (
        'isinstance(self.state, TakingOff | Landing) and status.mode_since == flight.mode_since',
        'isinstance(self.state, TakingOff | Landing)',
        rules.test_a_pilot_who_was_there_before_the_armed_status_has_taken_over,
    ),
    'a flight goes on after PX4 has disarmed': (
        'if not (status.armed and by_command and status.armed_since == flight.armed_since):',
        'if not by_command:',
        partial(rules.test_a_flight_is_over_once_px4_has_disarmed, Phase.MOVING, rules.COMMAND),
    ),
    'a goal may succeed after PX4 has disarmed': (
        'if not self._is_ours():\n            return False',
        'if False:\n            return False',
        partial(rules.test_a_flight_is_over_once_px4_has_disarmed, Phase.HOVERING, rules.COMMAND),
    ),
    'it climbs before the drone is ours': (
        'state.target if self._is_ours() else state.ground',
        'state.target',
        rules.test_it_climbs_only_after_px4_reports_armed,
    ),
    'a jump restarts a drone that is not ours yet': (
        'return self._is_ours() and (braking',
        'return (braking',
        partial(rules.test_until_it_is_ours_only_the_ground_is_commanded, 'cancel'),
    ),
    'it hovers before the drone is ours': (
        '(self._touches_ground() or not self._is_ours())',
        'self._touches_ground()',
        partial(rules.test_until_it_is_ours_only_the_ground_is_commanded, 'cancel'),
    ),
    'an arm command in a landing may stay open for ever': (
        'isinstance(state, TakingOff | Landing) and self._arm_overdue()',
        'isinstance(state, TakingOff) and self._arm_overdue()',
        partial(rules.check_arm_on_its_way, 'land', 'lost'),
    ),
    'a pilot who takes over in a failsafe is overlooked': (
        'if s.pilot_took_over:\n            return self',
        'if False:\n            return self',
        partial(rules.test_a_pilot_who_takes_over_during_a_failsafe_is_enough, False),
    ),
    'an old refusal closes a new arm command': (
        'refused and ack.stamp >= flight.after:',
        'refused:',
        rules.test_an_old_refusal_does_not_close_a_new_arm_command,
    ),
    'an old answer to a disarm settles an arm command': (
        'Ack.ACCEPTED and ack.stamp > flight.disarm_after:',
        'Ack.ACCEPTED:',
        rules.test_an_old_answer_to_a_disarm_does_not_settle_an_arm_command,
    ),
    'an old answer about Offboard counts': (
        'if ack.stamp >= state.asked_after:',
        'if True:',
        rules.test_an_old_answer_about_offboard_does_not_count,
    ),
    'a gap in the reports leaves an answered disarm alone': (
        'and (lost or self._clock_stopped() or',
        'and (self._clock_stopped() or',
        partial(rules.test_any_gap_in_the_reports_voids_an_answered_disarm, ft.Status),
    ),
    'an answer closes an arm command from before the clock went back': (
        'sent_at=sent_at, after=math.inf,',
        'sent_at=sent_at, after=clock.now,',
        partial(rules.test_only_a_disarm_sent_later_closes_an_arm_command_after_the_clock_ran_backwards, 3.0),
    ),
    'no disarm until the clock is back where it was': (
        'after=math.inf, disarm_due=due)',
        'after=math.inf)',
        rules.test_the_disarms_go_on_after_the_clock_ran_backwards,
    ),
    'the battery is remembered when the clock goes back': (
        'self.status = self.landed = self.position = self.battery = None\n            self.early',
        'self.status = self.landed = self.position = None\n            self.early',
        rules.test_a_battery_report_from_before_the_clock_ran_backwards_is_forgotten,
    ),
    'a sign of life counts from when it arrives': (
        'min(item.stamp, self.now)',
        'self.now',
        partial(rules.test_old_signs_of_life_do_not_keep_a_dead_program_alive, Phase.HOLDING),
    ),
    'a sign of life from the future counts': (
        'if item.completed_ticks > mission.ticks and in_time:',
        'if item.completed_ticks > mission.ticks:',
        partial(rules.test_a_sign_of_life_needs_a_time_but_its_cancelling_does_not, lambda now: now + 60.0),
    ),
    'an older sign of life moves the time back': (
        'max(mission.alive_at, min(item.stamp, self.now))',
        'min(item.stamp, self.now)',
        rules.test_a_sign_of_life_never_moves_the_time_back_or_ahead,
    ),
    'goals that come together are sorted': (
        'for item in inputs:\n            if isinstance(item, Takeoff | GoTo | Hold | Land):',
        "for item in sorted(inputs, key=lambda goal: getattr(goal, 'sequence', 0)):\n"
        '            if isinstance(item, Takeoff | GoTo | Hold | Land):',
        rules.test_goals_that_come_together_keep_their_order,
    ),
    'a takeoff succeeds before it is off the ground': (
        'arrived = not self._touches_ground() and self._near',
        'arrived = self._near',
        rules.test_a_finished_takeoff_is_off_the_ground,
    ),
    'the time without positions counts as having stayed there': (
        'settled_since = self.position.stamp\n        return self.position.stamp - ',
        'settled_since = self.now\n        return self.now - ',
        rules.test_nothing_is_reached_while_no_position_comes,
    ),
    'a position from before the goal counts': (
        'if not arrived or self.position.stamp <= self.entered_at:',
        'if not arrived:',
        rules.test_a_position_from_before_the_goal_does_not_count,
    ),
    'the ground is the one from the tick before arming': (
        'self._send_goto(self._here())\n        elif self._command_may_leave():\n            ground = self._here()',
        'state.aimed = self._here()\n            self._send_goto(state.aimed)\n        elif self._command_may_leave():\n            ground = state.aimed',
        partial(rules.test_the_ground_may_drift_in_the_last_step_before_arming, 1.0),
    ),
    'arm leaves together with the heartbeat': (
        'self.out.append(Arm())',
        'self.out += [Heartbeat(), Arm()]',
        rules.test_preparing_goes_in_order,
    ),
    'a command leaves close behind another message': (
        'return self.real - self.sent_at >= APART',
        'return True',
        rules.test_commands_keep_their_distance_when_ticks_come_close_together,
    ),
    'a heartbeat leaves close behind a command': (
        'if not tick or self._command_just_left():',
        'if not tick:',
        rules.test_commands_keep_their_distance_when_ticks_come_close_together,
    ),
    'a drone that has braked to land goes on sending': (
        'isinstance(state, Landing) and state.stop.until is not None',
        'isinstance(state, Landing) and state.asked_at is None',
        partial(rules.test_no_messages_in_quick_succession_hold_up_a_landing, True),
    ),
    'a clock that stops alone is not noticed': (
        'max(self.now - item.stamp, last - since)',
        'self.now - item.stamp',
        partial(rules.test_a_clock_that_stops_alone_does_not_hide_that_px4_flies_on, ft.Phase.MOVING),
    ),
    'what was known before the clock stopped alone still counts': (
        'and not self._told_too_early(Status, Landed)\n',
        '\n',
        partial(rules.test_after_a_clock_that_stopped_alone_only_new_reports_count, ft.Phase.IDLE, 0.35),
    ),
    'one message from the future counts as a clock that stopped': (
        'last - since)  #',
        'self.real - since if since else 0.0)  #',
        partial(rules.test_one_message_from_the_future_changes_nothing, 12, 0.0),
    ),
    'a new position does not end the time of those from the future': (
        'self.early.pop(type(item), None)',
        'pass',
        rules.test_a_clock_that_is_sometimes_late_changes_nothing,
    ),
    'an old arm command is answered though a newer report could not be read': (
        'self._arm_overdue() and self._safe() and',
        'self._arm_overdue() and',
        rules.test_no_disarm_while_a_newer_report_could_not_be_read,
    ),
    'it asks to land though a newer status could not be read': (
        ' and not self._told_too_early(Status):',
        ':',
        rules.test_a_pilot_who_came_while_the_clock_stood_still_is_not_landed,
    ),
    'an end that overtakes its begin is forgotten': (
        'self.used_ids.add(item.mission_id)',
        'pass',
        rules.test_an_end_that_overtakes_its_begin_still_ends_that_mission,
    ),
    'a jump restarts close behind the arm command': (
        'new_position and not self._command_just_left():',
        'new_position:',
        rules.test_a_jump_right_behind_the_arm_command_waits,
    ),
    'every takeoff climbs with 2 m/s': (
        'max_vertical_speed=speed',
        'max_vertical_speed=2.0',
        partial(rules.test_a_takeoff_climbs_at_the_speed_of_its_goal, 0.0, 1.0),
    ),
    'facing a point only counts the first turn': (
        'math.pi if face else',
        '',
        rules.test_the_time_for_facing_a_point_has_room_for_half_a_turn,
    ),
    'holding and braking turn as fast as PX4 can': (
        'None if heading is None else self.mission.limits.max_yaw_rate',
        'None',
        partial(rules.test_the_missions_turning_limit_holds_without_a_goto, 'hold'),
    ),
    'who took over is forgotten': (
        "getattr(state, 'code', None)",
        'None',
        rules.test_a_pilot_who_gives_offboard_back_is_still_in_control,
    ),
    'who took over hides what PX4 shows now': (
        'if code == Code.TAKEN_OVER:',
        "if getattr(state, 'code', None):",
        rules.test_what_px4_shows_now_says_more_than_who_took_over,
    ),
    'the ground is not checked again before arming': (
        'self._check_space(target)  # again',
        'pass  # again',
        rules.test_the_ground_may_drift_before_a_takeoff,
    ),
    'a refused start does not use up its ID': (
        'self.used_ids.add(request.mission_id)',
        'pass',
        rules.test_begin_mission,
    ),
    'the mission before the present one can be ended': (
        'known = item.mission_id == (self.mission.id if self.mission else self.last_mission[0])',
        'known = item.mission_id in (self.mission and self.mission.id, self.last_mission[0])',
        rules.test_only_the_present_mission_can_be_ended,
    ),
    'two messages of PX4 in one step are taken': (
        'for item in inputs) > 1:',
        'for item in inputs) > 9:',
        rules.test_two_messages_of_px4_in_one_step_are_refused,
    ),
    'an answered disarm is enough without fresh reports': (
        'and self._safe() and min(self.status.stamp, self.landed.stamp) > accepted:',
        'and self._safe():',
        rules.test_an_accepted_disarm_is_not_enough_without_fresh_reports,
    ),
    'an accepted "arm" counts as an answered disarm': (
        'elif ack.sender == Sender.DISARM and ack',
        'elif ack',
        partial(rules.test_other_answers_do_not_settle_it, 'LAND', 0),
    ),
    'an order to end during a landing is swallowed': (
        'case EndMission(mission_id=mission.id) if mission.ending is None:',
        'case EndMission(mission_id=mission.id) if mission.ending is None and not isinstance(self.state, Landing):',
        cell('mission end', Phase.LANDING),
    ),
    'an order to end that comes with the start is swallowed': (
        'self._remember(order)  # what',
        'pass  # what',
        partial(rules.test_an_order_to_end_that_comes_with_the_start_of_a_mission_ends_it, ft.LandNow(), True),
    ),
    'a mission end comes before lost data': (
        'if why := self._data_lost():\n            self._react',
        'if (why := self._data_lost()) and not (self.mission and self.mission.ending):\n            self._react',
        partial(rules.check_priority, 'data lost', 'mission end'),
    ),
    'a cancelled takeoff on the ground hovers': (
        'if isinstance(self.state, TakingOff) and (self._touches_ground() or not self._is_ours()):',
        'if False:',
        partial(table.test_a_takeoff_that_ends_on_the_ground_lands_and_disarms, 'goal cancelled'),
    ),
    'a lost position lands instead of going silent': (
        "'fail, ground',   'SILENT',             'SILENT',             'SILENT',             'SILENT',     'SILENT',   'note'),\n    'land now'",
        "'fail, ground',   'LAND',               'LAND',               'LAND',               'LAND',       'SILENT',   'note'),\n    'land now'",
        cell('position lost', Phase.MOVING),
    ),
    'a jump does not move the origin': (
        'self.mission.origin = add(self.mission.origin, (dx, dy, dz))',
        'pass',
        rules.test_the_jump_procedure_message_by_message,
    ),
    'a jump moves the origin the wrong way': (
        'self.mission.origin = add(self.mission.origin, (dx, dy, dz))',
        'self.mission.origin = sub(self.mission.origin, (dx, dy, dz))',
        partial(rules.test_a_jump_on_the_ground_moves_only_the_numbers, Phase.WAITING),
    ),
    'goals flow on during the jump procedure': (
        'if not self.restart:\n',
        'if True:\n',
        rules.test_the_jump_procedure_message_by_message,
    ),
    'a drone on the ground gets the jump procedure': (
        'if not self._steers() or self._touches_ground():',
        'if not self._steers():',
        rules.test_a_drone_that_touches_the_ground_again_in_a_takeoff_gets_no_restart,
    ),
    'the reset counter does not wrap around': (
        '((a - b) % 256 for',
        '(abs(a - b) for',
        rules.test_a_missed_jump_counts_also_when_the_counter_starts_again,
    ),
    'keep does not follow a heading jump': (
        'self.heading = new.heading',
        'pass',
        rules.test_a_heading_jump_while_turning,
    ),
    'braking aims at the present position': (
        'k = math.hypot(vx, vy) / n.brake_divisor + n.brake_lead',
        'k = 0.0',
        rules.test_the_stopping_point,
    ),
    'each Hold brakes from the beginning again': (
        "Holding(goal, getattr(self.state, 'stop', None) or self._stop())",
        'Holding(goal, Stop(self._stopping_point(), self.now + self.numbers.brake_limit))',
        rules.test_a_hold_takes_over_the_braking_with_its_point_and_limit,
    ),
    'a gust does not start the time of a Hold afresh': (
        'slow = state.stop.until is None and self._slow()',
        'slow = state.stop.until is None and (self._slow() or state.settled_since is not None)',
        rules.test_a_gust_starts_the_time_of_a_hold_afresh,
    ),
    'a Hold counts while it brakes': (
        'slow = state.stop.until is None and self._slow()',
        'slow = True',
        rules.test_hold_for_a_time_counts_from_when_the_drone_is_slow,
    ),
    'a Hold in wind has no limit': (
        'case Holding() if self.now > state.give_up_at',
        'case Holding() if False',
        partial(rules.test_a_hold_in_wind_that_never_stops_fails_and_the_drone_hovers, False),
    ),
    'arrived does not mean slow': (
        'return self._slow() and math.dist',
        'return math.dist',
        rules.test_arriving_means_slow_as_well,
    ),
    'a repeated goal number is accepted': (
        'if goal.sequence <= mission.last_sequence:',
        'if goal.sequence < mission.last_sequence:',
        rules.test_goal_numbers_only_grow_also_after_a_refusal,
    ),
    'a cancelled goal starts when it comes late': (
        'return goal.sequence <= self.cancelled_through or goal.sequence in self.cancelled',
        'return False',
        rules.test_a_cancelled_goal_cannot_start_later,
    ),
    'any sign of life counts, also from a frozen tree': (
        'if item.completed_ticks > mission.ticks and',
        'if item.completed_ticks >= mission.ticks and',
        rules.test_a_frozen_tree_does_not_look_alive,
    ),
    'an older message replaces a newer one': (
        'new = old is None or item.stamp > old.stamp',
        'new = True',
        rules.test_an_older_message_does_not_replace_a_newer_one,
    ),
    'a clock that runs backwards is not noticed': (
        'if self.now is not None and clock.now < self.now:',
        'if False:',
        partial(rules.test_a_clock_that_runs_backwards, Phase.MOVING),
    ),
    'a speed above the limit is quietly lowered': (
        "raise Refused(Code.OUTSIDE_LIMITS, f'{name} speed {asked:g} is above the limit of {limit:g}')",
        'return limit',
        rules.test_the_missions_limits_are_stricter_and_never_quietly_lowered,
    ),
    'a stamp from the future is accepted': (
        'if not 0 <= age <',
        'if not age <',
        partial(rules.test_frames_that_are_refused, 'body_level', -0.1),
    ),
    'the takeoff turns while touching the ground': (
        'heading = None if on_ground else self._heading_to_command()',
        'heading = self._heading_to_command()',
        rules.test_a_takeoff_does_not_turn_on_the_ground,
    ),
    'a low goal starts too fast': (
        'elif above(speed, n.low_speed):',
        'elif False:',
        rules.test_low_goal_checks_horizontal_speed_only,
    ),
    'a low goal interrupts braking': (
        'if isinstance(self.state, Holding | Hovering) and self.state.stop.until is not None:',
        'if False:',
        rules.test_low_goal_waits_for_braking,
    ),
    'a low goal replaces a distant target': (
        'elif isinstance(self.state, Moving) and above(math.dist(here[:2], self.state.target[:2]), n.low_sideways):',
        'elif False:',
        rules.test_low_goal_checks_running_target_before_speed_builds,
    ),
    'a low goal ignores the height it starts from': (
        'if (low_start or low_end) and above(math.hypot(x, y), n.low_sideways):',
        'if low_end and above(math.hypot(x, y), n.low_sideways):',
        rules.test_flying_low_allows_short_steps_and_refuses_long_ones,
    ),
    'a low goal ignores the height it ends at': (
        'if (low_start or low_end) and above(math.hypot(x, y), n.low_sideways):',
        'if low_start and above(math.hypot(x, y), n.low_sideways):',
        rules.test_flying_low_allows_short_steps_and_refuses_long_ones,
    ),
    'a low goal measures sideways from the start of the mission': (
        'and above(math.hypot(x, y), n.low_sideways):',
        'and above(math.hypot(target[0], target[1]), n.low_sideways):',
        rules.test_flying_low_when_replacing_a_goal_in_flight,
    ),
}


def broken_core(right, wrong):
    """The core with this one change. Its types are the real ones."""
    spec = importlib.util.find_spec('px4_flight_adapter.flight_core')
    source = spec.loader.get_source(spec.name)
    assert source.count(right) == 1, f'found {source.count(right)} times: {right}'
    module = importlib.util.module_from_spec(spec)
    exec(compile(source.replace(right, wrong), spec.origin, 'exec'), module.__dict__)
    return module


@pytest.mark.parametrize('name', BROKEN)
def test_a_broken_core_is_caught(name, monkeypatch):
    right, wrong, notice = BROKEN[name]
    # It must pass with an unchanged core that was made in the same way. Otherwise it may notice only that.
    monkeypatch.setattr(flight_world, 'flight_core', broken_core(right, right))
    notice()
    monkeypatch.setattr(flight_world, 'flight_core', broken_core(right, wrong))
    with pytest.raises((AssertionError, StopIteration, pytest.fail.Exception)):
        notice()


# Random flights that end badly with a broken core. They show that the judge can see it.
SEEDS = {
    'the heartbeat goes on while PX4 lands': 0,
    'the landing is asked again half a second later': 0,
    'the landing is asked with an old status': 40,
    'an open arm command is forgotten after a while': 1112,
    'a pilot who arms settles our arm command': 86,
    'a disarm is sent after a pilot was involved': 113,
    'each request to begin causes a disarm at once': 1,
    'a disarm is sent while an accepted one waits for its reports': 24,
    'a flight that no status showed is overlooked': 15,
    'a restart of PX4 goes unnoticed': 1710,
    'a restart of PX4 is guessed from the time of its mode': 2229,
    'whoever arms in Offboard, the flight is ours': 194,
    'a pilot who gives Offboard back between two reports goes unnoticed': 8,
    'a flight goes on after PX4 has disarmed': 3081,
    'it climbs before the drone is ours': 0,
    'a sign of life counts from when it arrives': 37,
    'an order to end during a landing is swallowed': 548,
    'a mission end comes before lost data': 119,
    'a lost position lands instead of going silent': 117,
    'a jump does not move the origin': 81,
    'a jump moves the origin the wrong way': 26,
    'a drone on the ground gets the jump procedure': 171,
    'a cancelled goal starts when it comes late': 3,
    'a clock that runs backwards is not noticed': 22,
    'our arm command explains any end': 86,
    'the quiet time goes on after a flight that no status showed': 30,
    'a gust does not start the time of a Hold afresh': 43,
    'a low goal ignores the height it starts from': 275,
    'a low goal ignores the height it ends at': 37,
}


LOW_SEEDS = {
    'a low goal starts too fast': 27,
    'a low goal interrupts braking': 16,
    'a low goal replaces a distant target': 300,
}


# These need a bad connection.
BAD_SEEDS = {
    'a clock that stops alone is not noticed': 2,
    'an end that overtakes its begin is forgotten': 0,
    'what was known before the clock stopped alone still counts': 316,
    'an old arm command is answered though a newer report could not be read': 1413,
}


@pytest.mark.parametrize('name', BAD_SEEDS)
def test_the_judge_sees_it_over_a_bad_connection(name, monkeypatch):
    right, wrong, _ = BROKEN[name]
    bad = partial(flight_random.fly, BAD_SEEDS[name], kind=flight_random.BadConnection)
    assert not bad().safety
    monkeypatch.setattr(flight_world, 'flight_core', broken_core(right, wrong))
    assert bad().safety


# These only cost the mission something. The drone stays safe.
LATE_SEEDS = {
    'an armed status with the stamp of the command is not ours': 20,
    'a refusal with the stamp of the command is ignored': 589,
}


@pytest.mark.parametrize('name', LATE_SEEDS)
def test_the_judge_sees_what_costs_a_mission(name, monkeypatch):
    right, wrong, _ = BROKEN[name]
    assert not flight_random.fly(LATE_SEEDS[name], low_flight=False).availability
    monkeypatch.setattr(flight_world, 'flight_core', broken_core(right, wrong))
    assert flight_random.fly(LATE_SEEDS[name], low_flight=False).availability


@pytest.mark.parametrize('name', SEEDS | LOW_SEEDS)
def test_the_judge_of_the_random_flights_sees_it(name, monkeypatch):
    right, wrong, _ = BROKEN[name]
    seed = (SEEDS | LOW_SEEDS)[name]
    assert not flight_random.fly(seed, low_flight=name in LOW_SEEDS).safety
    monkeypatch.setattr(flight_world, 'flight_core', broken_core(right, wrong))
    assert flight_random.fly(seed, low_flight=name in LOW_SEEDS).safety
