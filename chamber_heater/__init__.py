"""Kalico chamber heater plugin: Klipper glue.

Parses config, runs the reactor timer and registers G-code commands. All
control decisions live in the pure core (controller, watchdog, wait).
"""
from __future__ import annotations

import dataclasses
import logging
import math

from .controller import Controller, Decision, Inputs
from .settings import RUNTIME_TUNABLE, Settings, SettingsError, tuned, validate
from .wait import WaitCondition, WaitOutcome

try:
    from greenlet import getcurrent as _getcurrent  # Kalico's reactor dependency
except ImportError:  # the tests run without it and never use _SdDispatch
    _getcurrent = None

_REQUIRED = ("body_max", "max_fin_temp")


class _Wait:
    """One running M191 / CHAMBER_HEATER_WAIT. A plain object without value
    equality, so removing it from the running list removes this wait and
    never an overlapping one that looks the same."""

    __slots__ = ("abort",)

    def __init__(self) -> None:
        self.abort: str | None = None


class _SdDispatch:
    """Stands in for virtual_sdcard's gcode object and notes which greenlet
    runs the current SD line. Every other attribute goes to the real one.

    Each top-level command runs in its own reactor greenlet, and a command
    keeps that greenlet while it waits without the G-code lock. So a wait in
    this greenlet belongs to the SD line, and a console command typed while
    the SD line sits in any lock-free wait (this module's, manual_probe's,
    ...) runs in a different one.

    It also notes whether pause_resume was paused when the line started. An
    SD line only starts while the print is not paused, so a pause set then is
    a leftover (SDCARD_RESET_FILE or SDCARD_PRINT_FILE during a pause leave
    is_paused and sd_paused set), not a PAUSE of this print."""

    def __init__(self, gcode, pause=None) -> None:
        self._gcode = gcode
        self._pause = pause
        self.greenlet = None
        self.paused_at_start = False

    def run_script(self, script):
        prev = self.greenlet, self.paused_at_start
        self.greenlet = _getcurrent()
        self.paused_at_start = bool(getattr(self._pause, "is_paused", False))
        try:
            return self._gcode.run_script(script)
        finally:
            self.greenlet, self.paused_at_start = prev

    def is_current(self) -> bool:
        return self.greenlet is not None and self.greenlet is _getcurrent()

    def __getattr__(self, name):
        return getattr(self._gcode, name)


class ChamberHeater:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.reactor = self.printer.get_reactor()
        self.gcode = self.printer.lookup_object("gcode")
        self._config_error = config.error
        self.fin_name = config.get("fin_heater")
        self.chamber_name = config.get("chamber_sensor")

        defaults = {
            f.name: f.default
            for f in dataclasses.fields(Settings)
            if f.default is not dataclasses.MISSING
        }
        values = {}
        for f in dataclasses.fields(Settings):
            if f.name in _REQUIRED:
                values[f.name] = config.getfloat(f.name)
            else:
                values[f.name] = config.getfloat(f.name, defaults[f.name])
        self._settings = Settings(**values)
        self.controller: Controller | None = None

        self.pheaters = self.printer.load_object(config, "heaters")
        self.fin = None
        self.chamber = None
        self._heater_mode = False
        self._goal = 0.0
        # One entry per running M191 / CHAMBER_HEATER_WAIT (a console wait can
        # overlap a macro wait); each holds that wait's abort reason.
        self._waits: list[_Wait] = []
        self._sd_dispatch: _SdDispatch | None = None
        self._shutdown = False
        self._timer = None
        self._last: Decision | None = None

        gcode = self.gcode
        prev = gcode.register_command("TURN_OFF_HEATERS", None)
        if prev is not None:
            help_text = gcode.get_command_help().get("TURN_OFF_HEATERS")

            def turn_off_heaters(gcmd, _prev=prev):
                try:
                    _prev(gcmd)
                finally:
                    # Also when _prev raises (a heater is being PID
                    # calibrated): a cancel macro must still end the waits.
                    self._abort_waits("heaters turned off")
                    # Through _set_goal: when _prev raised, a heater-mode
                    # chamber still has its target.
                    try:
                        self._set_goal(0.0)
                    except Exception:
                        # Keep _prev's error as the one raised. When _prev
                        # succeeded it already turned the chamber heater off.
                        logging.exception("chamber_heater: clearing the chamber goal failed")
                    self._reset_controller()

            gcode.register_command("TURN_OFF_HEATERS", turn_off_heaters, desc=help_text)
        gcode.register_command(
            "M141", self.cmd_M141, desc="Set chamber temperature"
        )
        gcode.register_command(
            "M191", self.cmd_M191, desc="Set chamber temperature and wait"
        )
        gcode.register_command(
            "CHAMBER_HEATER_WAIT",
            self.cmd_CHAMBER_HEATER_WAIT,
            desc="Wait until the chamber reaches MINIMUM (goal unchanged)",
        )
        gcode.register_command(
            "SET_CHAMBER_HEATER",
            self.cmd_SET_CHAMBER_HEATER,
            desc="Show or change chamber heater tuning (KP KI BIAS INTEGRAL_MAX INTEGRAL_BAND MIN_FIN_DELTA)",
        )
        gcode.register_command(
            "CHAMBER_HEATER_STATUS",
            self.cmd_STATUS,
            desc="Report chamber heater state",
        )
        gcode.register_command(
            "CHAMBER_HEATER_PAUSE",
            self.cmd_PAUSE,
            desc="Pause the chamber heater (e.g. door open)",
        )
        gcode.register_command(
            "CHAMBER_HEATER_RESUME",
            self.cmd_RESUME,
            desc="Resume the chamber heater",
        )

        self.printer.register_event_handler("klippy:connect", self._handle_connect)
        self.printer.register_event_handler("klippy:ready", self._handle_ready)
        self.printer.register_event_handler("klippy:shutdown", self._handle_shutdown)
        # Sent by virtual_sdcard.do_cancel only, never on a normal print end.
        self.printer.register_event_handler(
            "print_stats:cancelled_printing", self._handle_print_cancelled
        )

    # -- lifecycle ---------------------------------------------------------

    def _handle_connect(self):
        self.fin = self.pheaters.lookup_heater(self.fin_name)
        self.chamber = self.printer.lookup_object(self.chamber_name)
        self._heater_mode = hasattr(self.chamber, "set_temp")
        try:
            validate(self._settings, self.fin.max_temp)
        except SettingsError as e:
            raise self._config_error(f"chamber_heater: {e}")
        self.controller = Controller(self._settings)
        vsd = self.printer.lookup_object("virtual_sdcard", None)
        if vsd is None:
            return
        if _getcurrent is None:
            cause = "the greenlet module could not be imported"
        elif not hasattr(vsd, "gcode"):
            cause = "unknown [virtual_sdcard] layout"
        else:
            if not isinstance(vsd.gcode, _SdDispatch):
                pause = self.printer.lookup_object("pause_resume", None)
                vsd.gcode = _SdDispatch(vsd.gcode, pause)
            self._sd_dispatch = vsd.gcode
            return
        logging.warning(
            "chamber_heater: cannot hook [virtual_sdcard] (%s);"
            " SD print waits will not hold idle_timeout or abort on PAUSE",
            cause,
        )

    def _handle_ready(self):
        self._timer = self.reactor.register_timer(self._cycle, self.reactor.NOW)

    def _handle_shutdown(self):
        self._shutdown = True

    def _handle_print_cancelled(self):
        # A cancel without TURN_OFF_HEATERS (base CANCEL_PRINT, a custom
        # macro) must still stop the chamber heating toward the print's goal.
        self._abort_waits("print cancelled", replace=True)
        self._set_goal(0.0)
        self._reset_controller()

    def _is_sd_line(self) -> bool:
        """True while the running command belongs to the SD print line."""
        sd = self._sd_dispatch
        return sd is not None and sd.is_current()

    def _check_sd_not_cancelled(self, gcmd, name: str) -> None:
        """The SD line that was running when the print got cancelled goes on
        until it ends (only a G-code error stops it). If it sets a goal or
        waits after the cancel (a cancel during an earlier lock-free step of
        PRINT_START), stop it here instead of heating again."""
        if not self._is_sd_line():
            return
        stats = self.printer.lookup_object("print_stats", None)
        if getattr(stats, "state", None) == "cancelled":
            raise gcmd.error("%s: print cancelled" % name)

    def _kick(self):
        if self._timer is not None:
            self.reactor.update_timer(self._timer, self.reactor.NOW)

    def _reset_controller(self):
        if self.controller is not None:
            self.controller.clear_pause()
        self._kick()

    # -- helpers -----------------------------------------------------------

    def _current_goal(self) -> float:
        if self._heater_mode:
            return self.chamber.get_temp(self.reactor.monotonic())[1]
        return self._goal

    def _chamber_temp(self, eventtime) -> float | None:
        temp = self.chamber.get_temp(eventtime)[0]
        if not math.isfinite(temp) or temp <= 0.0:
            return None
        return temp

    def _set_goal(self, value: float) -> None:
        if self._heater_mode:
            self.chamber.set_temp(value)
        else:
            self._goal = value

    # -- timer -------------------------------------------------------------

    def _fail(self, msg: str):
        self.printer.invoke_shutdown(msg)
        return self.reactor.NEVER

    def _cycle(self, eventtime):
        if self._shutdown:
            return self.reactor.NEVER
        try:
            fin_temp, fin_target = self.fin.get_temp(eventtime)
            if not math.isfinite(fin_temp):
                return self._fail(
                    f"chamber_heater: heater '{self.fin_name}': "
                    "invalid fin temperature reading"
                )
            fin_power = self.fin.get_status(eventtime)["power"]
            max_power = self.fin.get_max_power()
            if max_power > 0:
                fin_power /= max_power  # fraction of the heater's max_power
            inp = Inputs(
                eventtime,
                self._current_goal(),
                self._chamber_temp(eventtime),
                fin_temp,
                fin_target,
                fin_power,
            )
            decision = self.controller.update(inp)
            self._last = decision
            if decision.shutdown is not None:
                return self._fail(
                    f"chamber_heater: heater '{self.fin_name}': {decision.shutdown}"
                )
            if decision.write_target is not None:
                self.fin.set_temp(decision.write_target)
            return eventtime + self.controller.settings.cycle_time
        except Exception as e:
            logging.exception("chamber_heater cycle failed")
            return self._fail(f"chamber_heater internal error: {e}")

    # -- G-code ------------------------------------------------------------

    def cmd_M141(self, gcmd):
        target = gcmd.get_float("S", minval=0.0)
        if target > 0:
            self._check_sd_not_cancelled(gcmd, "M141")
        self._set_goal(target)
        self.controller.clear_pause()
        self._kick()

    def cmd_M191(self, gcmd):
        target = gcmd.get_float("S", minval=0.0)
        if target > 0:
            self._check_sd_not_cancelled(gcmd, "M191")  # before setting the goal
        self._set_goal(target)
        self.controller.clear_pause()
        self._kick()
        if target == 0:
            return
        self._wait(gcmd, "M191", None)

    def cmd_CHAMBER_HEATER_WAIT(self, gcmd):
        minimum = gcmd.get_float("MINIMUM", above=0.0)
        # A cancel clears the goal, so check it before the goal check.
        self._check_sd_not_cancelled(gcmd, "CHAMBER_HEATER_WAIT")
        if self._current_goal() <= 0:
            raise gcmd.error(
                "CHAMBER_HEATER_WAIT: no chamber goal set (use M141 first)"
            )
        self._wait(gcmd, "CHAMBER_HEATER_WAIT", minimum)

    def _abort_waits(self, reason: str, replace: bool = False) -> None:
        """Make every running wait raise instead of returning. A cancel macro
        usually runs TURN_OFF_HEATERS before the SD cancel, so the cancel
        reason replaces the heaters-off one."""
        for wait in self._waits:
            if replace or wait.abort is None:
                wait.abort = reason

    # Kalico's heater waits hold the G-code lock, which keeps idle_timeout from
    # firing. These waits release it (so cancel works), so without this
    # idle_timeout would run its gcode (TURN_OFF_HEATERS) during a long chamber
    # heat-up and abort the print. During an SD print the wait pushes
    # idle_timeout's timer back on every check instead of changing its value,
    # so the value macros and SET_IDLE_TIMEOUT see stays the configured one,
    # and the printer gets one normal idle window after the wait ends. The
    # wait's own timeout bounds this, so with wait_timeout 0 the wait does not
    # hold idle_timeout (otherwise nothing would ever turn the heaters off).
    # Console waits and streamed prints keep idle_timeout as their safety
    # limit: nobody may be watching the heaters.
    # The push is at least _IDLE_HOLD_MIN seconds so an idle_timeout shorter
    # than the check interval (wait_while checks once a second) cannot fire
    # between two checks. It also applies in the "Printing" state: otherwise
    # idle_timeout could switch to "Ready" just after a check and re-arm for
    # less than a second. The switch to "Ready" then waits until the wait ends.
    # "Idle" is left alone (its timer is off, and firing it would leave Idle).

    _IDLE_HOLD_MIN = 2.0

    def _hold_idle_timeout(self, idle, eventtime: float) -> None:
        timeout = getattr(idle, "idle_timeout", 0.0)
        timer = getattr(idle, "timeout_timer", None)
        if timer is None or not timeout > 0:
            return  # idle_timeout disabled (timeout: 0) or unknown: leave it
        if getattr(idle, "state", None) in ("Ready", "Printing"):
            hold = max(timeout, self._IDLE_HOLD_MIN)
            self.reactor.update_timer(timer, eventtime + hold)

    _PAUSED = "print paused"

    def _clear_pause(self, gcmd, pause) -> None:
        """Drop a pause left from an SD wait that is about to end the print
        with an error, whatever the abort reason (a cancel can overwrite
        "print paused", and a PAUSE can follow another abort). Otherwise a
        later RESUME would restore stale state, and a stale sd_paused (which
        CLEAR_PAUSE leaves set) would make CANCEL_PRINT treat the ended file
        as a paused SD print."""
        if pause is None:
            return
        if not (getattr(pause, "is_paused", False) or getattr(pause, "sd_paused", False)):
            return
        if hasattr(pause, "sd_paused"):
            pause.sd_paused = False
        try:
            if hasattr(gcmd, "run_script"):
                gcmd.run_script("CLEAR_PAUSE")
            else:  # Kalico bleeding-edge-v2
                self.gcode.run_script_from_command("CLEAR_PAUSE")
        except Exception:
            # Keep the wait's own error as the one raised.
            logging.exception("chamber_heater: CLEAR_PAUSE failed")

    def _wait(self, gcmd, name: str, minimum: float | None) -> None:
        """Block the command (not the G-code lock) until the chamber is warm."""
        if self.printer.get_start_args().get("debugoutput") is not None:
            return
        settings = self.controller.settings
        cond = WaitCondition(
            self.reactor.monotonic(),
            settings.wait_timeout,
            settings.wait_tolerance,
            minimum,
        )
        outcome = {"value": WaitOutcome.WAITING}
        # Set by _abort_waits (TURN_OFF_HEATERS, SD print cancel) or a PAUSE.
        # Kalico's print cancel never fires the wait interrupt token, so these
        # explicit signals are how a cancel reaches the wait.
        wait = _Wait()
        # is_cmd_from_sd() stays true while the SD line sits in any lock-free
        # wait, so it cannot tell the SD line from a console command typed
        # meanwhile. The greenlet can, see _SdDispatch.
        sd_print = self._is_sd_line()
        # A PAUSE during the wait runs its macro (park, SAVE_GCODE_STATE) right
        # away, but Kalico pauses an SD print only after the current line, and
        # RESUME fails with "SD busy" until then. The rest of the calling macro
        # (PRINT_START) would run from the parked position and RESUME would
        # restore stale state, so in an SD print a PAUSE (a change to paused,
        # also after a RESUME during the wait) ends the wait with an error.
        # Streamed prints pause on the host side, after the macro, as usual.
        pause = self.printer.lookup_object("pause_resume", None) if sd_print else None
        paused = {"value": bool(getattr(pause, "is_paused", False))}
        if paused["value"] and not self._sd_dispatch.paused_at_start:
            # A PAUSE that came during an earlier lock-free step of this line
            # (the print pauses only after the line). A pause already set when
            # the line started is a leftover, see _SdDispatch.
            wait.abort = self._PAUSED
        # wait_timeout 0 has no limit of its own, so idle_timeout stays the limit.
        idle = (
            self.printer.lookup_object("idle_timeout", None)
            if sd_print and settings.wait_timeout > 0
            else None
        )

        def check(eventtime):
            self.gcode.respond_raw(self.pheaters._get_temp(eventtime))
            now_paused = bool(getattr(pause, "is_paused", False))
            if wait.abort is None and now_paused and not paused["value"]:
                wait.abort = self._PAUSED
            paused["value"] = now_paused
            if wait.abort is not None:
                return False
            if idle is not None:
                self._hold_idle_timeout(idle, eventtime)
            outcome["value"] = cond.check(
                eventtime, self._current_goal(), self._chamber_temp(eventtime)
            )
            return outcome["value"] is WaitOutcome.WAITING

        # Already aborted (PAUSE earlier in the line): do not release the
        # G-code lock, or queued console commands would run first.
        if wait.abort is None:
            self._waits.append(wait)
            try:
                run_unlocked = getattr(gcmd, "run_without_gcode_lock", None)
                if run_unlocked is not None:
                    run_unlocked(gcmd.wait_while, check)
                else:
                    # Kalico bleeding-edge-v2 has no per-command lock release:
                    # wait holding the lock, like TEMPERATURE_WAIT. Console
                    # commands queue until the wait ends; HEATER_INTERRUPT
                    # aborts it.
                    self.printer.wait_while(check)
            finally:
                self._waits.remove(wait)  # by identity, see _Wait
            # A PAUSE macro that held the G-code lock when the last check
            # passed (it yields before PAUSE_BASE sets is_paused) has finished
            # by now.
            if wait.abort is None and getattr(pause, "is_paused", False) and not paused["value"]:
                wait.abort = self._PAUSED
        # The G-code lock is held again here, so a cancel macro that ran during
        # the wait has finished. The rest of the calling macro (PRINT_START) is
        # still queued, and only a G-code error stops it. During an SD print
        # that error also runs the [virtual_sdcard] on_error_gcode and, after
        # a cancel, makes print_stats send error_printing as well (accepted:
        # print_stats keeps state "cancelled").
        if wait.abort is not None:
            if sd_print:
                self._clear_pause(gcmd, pause)
            raise gcmd.error("%s: %s, wait aborted" % (name, wait.abort))
        if outcome["value"] is WaitOutcome.OFF:
            # Goal set to 0 on purpose (M141 S0) while the print goes on: end
            # the wait and continue, the user took over the fin heater.
            gcmd.respond_info("%s: chamber goal cleared, wait ended" % name)
            return
        if outcome["value"] is WaitOutcome.TIMEOUT:
            raise gcmd.error(
                "%s: chamber did not reach %.1f °C within %.0f min"
                % (name, cond.threshold(self._current_goal()), settings.wait_timeout)
            )

    def cmd_SET_CHAMBER_HEATER(self, gcmd):
        changes = {}
        for key, raw in gcmd.get_command_parameters().items():
            name = key.lower()
            try:
                value = float(raw)
            except ValueError:
                raise gcmd.error(f"{name} must be a number, got '{raw}'")
            changes[name] = value
        if changes:
            try:
                new = tuned(self.controller.settings, self.fin.max_temp, **changes)
            except SettingsError as e:
                raise gcmd.error(str(e))
            self.controller.set_settings(new)
        s = self.controller.settings
        gcmd.respond_info(
            "chamber_heater: "
            + " ".join("%s=%g" % (n, getattr(s, n)) for n in RUNTIME_TUNABLE)
        )

    def cmd_STATUS(self, gcmd):
        st = self.get_status(self.reactor.monotonic())
        chamber = self._chamber_temp(self.reactor.monotonic())
        fin_temp = self.fin.get_temp(self.reactor.monotonic())[0]
        gcmd.respond_info(
            "%s goal=%.1f chamber=%s fin_target=%.1f fin_temp=%.1f p_term=%.2f integral=%.2f cap=%.1f"
            % (
                st["state"],
                st["goal"],
                "n/a" if chamber is None else "%.1f" % chamber,
                st["fin_target"],
                fin_temp,
                st["p_term"],
                st["integral"],
                st["cap"],
            )
        )

    def cmd_PAUSE(self, gcmd):
        gcmd.respond_info(self.controller.pause())
        self._kick()

    def cmd_RESUME(self, gcmd):
        gcmd.respond_info(self.controller.resume())
        self._kick()

    # -- status ------------------------------------------------------------

    def get_status(self, eventtime):
        d = self._last
        wd = (
            self.controller.watchdog.status(eventtime)
            if self.controller is not None
            else {"armed": False, "elapsed": 0}
        )
        return {
            "state": d.state if d else "off",
            "goal": self._current_goal() if self.chamber is not None else 0.0,
            "fin_target": d.target if d else 0.0,
            "cap": d.cap if d else 0.0,
            "integral": d.integral if d else 0.0,
            "p_term": d.p_term if d else 0.0,
            "waiting": bool(self._waits),
            "watchdog_armed": bool(wd["armed"]),
            "watchdog_elapsed": wd["elapsed"],
        }

    def stats(self, eventtime):
        st = self.get_status(eventtime)
        return (
            st["state"] != "off",
            "chamber_heater: state=%s goal=%.1f fin_target=%.1f integral=%.2f cap=%.1f"
            % (st["state"], st["goal"], st["fin_target"], st["integral"], st["cap"]),
        )


def load_config(config):
    return ChamberHeater(config)
