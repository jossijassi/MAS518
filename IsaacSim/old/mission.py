"""The mission: fetch a clamp from the shelf, mount it on the riser at the clamp point, repeat.

State machine (one state per frame, transitions when the arm reports "arrived"):

    STANDBY    wait in the standby pose until the tracker is stable, the riser is waiting at a
               clamp point, and there is a clamp left on the shelf
    PRE_GRASP  move to a point GRASP_PRE_DISTANCE in front of the next clamp
    GRASP      move straight in to the clamp -> the clamp now follows the tool
    LIFT       back out to the pre-grasp point
    TO_RISER   via the standby pose (keeps the arm clear of the shelf and the riser)
    MOUNT      approach the riser at the clamp point, go in, hold -> the clamp now follows the riser,
               the riser is told it can lower to the next point
    RETREAT    back to standby, then STANDBY again

Each state uses one arm primitive: go_to(pose) or step_clamp(...). No planning: the arm moves
point to point in joint space, and the via points keep it out of trouble."""
import numpy as np

import sim_config as config


class Mission:
    def __init__(self, arm, clamps, riser):
        self.arm, self.clamps, self.riser = arm, clamps, riser
        self.state = "STANDBY"
        self.current_clamp = None
        self.state_start_time = 0.0

    def _enter(self, state, t):
        print(f"  mission: {self.state} -> {state} (t={t:.1f}s)")
        self.state = state
        self.state_start_time = t

    # ---------------------------------------------------------------- grasp geometry
    def grasp_poses(self, clamp_path):
        """(pre-grasp TCP position, grasp TCP position, aim) for a clamp on the shelf.
        The tool approaches along GRASP_APPROACH_DIR (world) and aims the same way."""
        clamp_position = self.clamps.clamp_position(clamp_path) + np.asarray(config.GRASP_POINT_OFFSET, dtype=float)
        approach = np.asarray(config.GRASP_APPROACH_DIR, dtype=float)
        approach /= np.linalg.norm(approach)
        grasp = clamp_position - approach * config.GRASP_CONTACT_DISTANCE
        pre_grasp = clamp_position - approach * config.GRASP_PRE_DISTANCE
        return pre_grasp, grasp, approach

    # ---------------------------------------------------------------- per frame
    def step(self, t, estimate_xy, predicted_path, tracking_stable):
        """Runs one frame of the mission. Returns a short phase name for the status line."""
        arm, clamps, riser = self.arm, self.clamps, self.riser
        standby_position, standby_aim = arm.goal_standby()

        if self.state == "STANDBY":
            arm.go_to(standby_position, standby_aim)
            ready = (tracking_stable and riser.state == riser.WAIT and clamps.next_on_shelf() is not None
                     and t - self.state_start_time > config.MISSION_MIN_STANDBY_SEC)
            if ready:
                self.current_clamp = clamps.next_on_shelf()
                self._enter("PRE_GRASP", t)

        elif self.state == "PRE_GRASP":
            pre_grasp, _, approach = self.grasp_poses(self.current_clamp)
            if arm.go_to(pre_grasp, approach):
                self._enter("GRASP", t)

        elif self.state == "GRASP":
            pre_grasp, grasp, approach = self.grasp_poses(self.current_clamp)
            if arm.go_to(grasp, approach):
                # PLACEHOLDER for the real gripping mechanism: from here on the clamp follows the tool
                clamps.grasp(self.current_clamp, arm.tool_xform)
                self.lift_target = (pre_grasp, approach)       # remember: the clamp moves now, its slot does not
                self._enter("LIFT", t)

        elif self.state == "LIFT":
            if arm.go_to(*self.lift_target):
                self._enter("TO_RISER", t)

        elif self.state == "TO_RISER":
            if arm.go_to(standby_position, standby_aim):
                self._enter("MOUNT", t)

        elif self.state == "MOUNT":
            clamp_z = riser.clamp_world_z(t)
            if estimate_xy is None or clamp_z is None or riser.state != riser.WAIT:
                arm.go_to(standby_position, standby_aim)        # lost the riser: hold position
            else:
                riser_xy = arm.riser_xy_to_use(estimate_xy, predicted_path)
                phase, attached = arm.step_clamp(riser_xy, clamp_z)
                if attached:
                    # PLACEHOLDER for the real locking mechanism: "held on target long enough" counts
                    # as mounted, and the clamp follows the riser part from here on
                    part_index = riser.active[0]
                    clamps.mount(self.current_clamp, f"/World/Riser/part_{part_index}")
                    riser.clamp_done()
                    self.current_clamp = None
                    self._enter("RETREAT", t)
                return f"MOUNT/{phase}"

        elif self.state == "RETREAT":
            if arm.go_to(standby_position, standby_aim):
                self._enter("STANDBY", t)

        return self.state
