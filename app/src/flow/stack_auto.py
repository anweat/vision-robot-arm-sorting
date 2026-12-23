"""for_each `order: stack_auto` (extension, not accepted on the arm): blocks lying anywhere become a tower.

Plans every choice of base and of the first two blocks to put on it, takes the one whose grasps are most likely
to hold, and yields blocks to the script's own plan / grasp / check / place body. It sends no move itself; after an
empty grasp it asks for the script's scan again through `rescan`, and only while nothing is stacked yet: the
ordinary scan cannot see a tower, and a push could knock it over.

Every grasp here keeps clear of the other blocks, in the comparison and in the plan that runs (GRASP_TIERS). The
planner's last tier leaves the neighbours out of the grasp checks; on 2026-12-23 that put the gripper's servo onto
the top of a two-block tower while it reached for the block behind. With no clear grasp left the tower stays as is.

The other orders (reach, scene, stack_plan) do not use this module.
"""
import math
import time
from dataclasses import replace

from . import stages as ST, steps as SP
from .session import FlowSession
from planning import release as RL          # flow.stages puts src/ on the path

# Share of real grasps that held, 2026-12-22/23 (about 20 grasps, so a ranking, not a promise):
# faces aligned and J5 near 92: all; not aligned (the jaw squares the block): about 2 in 3; aligned with J5 far
# from 92: about 1 in 7.
HOLD_ALIGNED, HOLD_TWISTED, HOLD_FAR = 0.9, 0.65, 0.2
ALIGNED_DEG = 3.0
GOOD_J5 = (88.0, 105.0)
TWISTED_J5 = (60.0, 105.0)
GRASP_TIERS = ("full", "touching")       # never "pipeline": it ignores the neighbouring blocks, a tower included
TIER = dict(full=1.0, touching=0.95)
# TEMPORARY trial, 2026-12-23: how far a block may lean when let go on another one, while this order runs (the
# config keeps 8 for everything else). Red 18.5 cm out onto blue at 26 cm leans 11 deg at least. Not seen on the arm.
STACK_TILT_DEG = 17.0
GRASP_TRIES = 3        # other jaw turns tried for one block before its best is kept
MAX_BLOCKS = 5         # nearest ones considered
MAX_PAIRS = 6          # base + second level, best first, for which the third level is planned too
MIN_VIEWS, MIN_SCORE = 3, 0.3       # a detection below these and without a sticker is no block (as in stack3.yaml)
MAX_RETRIES = 2        # empty grasps answered with a new scan
BUDGET_S = 25.0        # stop comparing after this long once there is something to do


def chance(summary: dict) -> float:
    """How likely the planned grasp holds."""
    j5, off = float(summary["j5"]), abs(float((summary.get("grasp") or {}).get("residual_deg") or 0.0))
    if off < ALIGNED_DEG:
        p = HOLD_ALIGNED if GOOD_J5[0] <= j5 <= GOOD_J5[1] else HOLD_FAR
    else:
        p = HOLD_TWISTED if TWISTED_J5[0] <= j5 <= TWISTED_J5[1] else HOLD_FAR
    return p * TIER.get(summary.get("grasp_tier"), 0.0)


def prepared(block: dict, failed_j5=()) -> dict:
    """`block` as the plan step takes it: its own solving tiers, from the observe pose the plans start at."""
    return dict(block, failed_j5=list(failed_j5), _stack_start=list(ST.OBSERVE)[:5] + [30],
                _stack_tuning=dict(search=dict(grasp_tiers=list(GRASP_TIERS))))


class NoTower(RuntimeError):
    """No order reaches the asked height; raised before anything moves, its text is the run's stop reason."""


class Chooser:
    """Plans on copies of the context: the run's scene, tower and block stay as they are."""

    def __init__(self, ctx, levels: int, clock=time.monotonic):
        self.ctx, self.levels, self.clock = ctx, levels, clock
        self.missed: dict | None = None      # the block of the last empty grasp, with the J5 that failed
        self.probes = 0

    def _avoid(self, block: dict) -> list:
        m = self.missed
        near = m is not None and math.dist(m["centre_m"][:2], block["centre_m"][:2]) <= SP.FIND_RADIUS_M
        return list(m.get("failed_j5") or []) if near else []

    def grasp(self, ctx, name: str):
        """(chance, block to yield, context it was planned in) for `name` onto ctx's tower; None: no plan."""
        block = next(b for b in SP.blocks(ctx.scene) if b["name"] == name)
        avoid, best = self._avoid(block), None
        for _ in range(GRASP_TRIES):
            self.probes += 1
            probe = replace(ctx, sess=FlowSession(self.ctx.sess.path / "stack-auto" / f"{self.probes:03d}"),
                            block=prepared(block, avoid), tower=list(ctx.tower), sorted=list(ctx.sorted))
            out = SP.plan(probe, to="stack", on="top", levels=self.levels)
            if out.result != "ok":
                self.ctx.sess.append("stack_auto.jsonl", dict(event="refused", n=self.probes, block=name,
                                     tower=list(ctx.tower), reason=out.summary))
                break
            s = probe.block_session().load("plan.json")["plans"][0]["summary"]
            p = chance(s)
            self.ctx.sess.append("stack_auto.jsonl", dict(event="probe", n=self.probes, block=name, tower=list(ctx.tower),
                                 j5=s["j5"], residual_deg=(s.get("grasp") or {}).get("residual_deg"),
                                 tier=s.get("grasp_tier"), chance=round(p, 3)))
            if best is None or p > best[0]:
                best = (p, prepared(block, avoid), probe)
            if p >= HOLD_TWISTED * TIER["touching"]:
                break
            avoid = avoid + [float(s["j5"])]
        return best

    def next_on_tower(self, ctx=None):
        """The best block for the tower as it stands."""
        ctx = ctx or self.ctx
        found = [g for b in self._near(ctx) if b["name"] not in ctx.tower and (g := self.grasp(ctx, b["name"]))]
        return max(found, key=lambda g: g[0], default=None)

    def start(self):
        """(base block, second-level block) with the most levels to expect, or None."""
        began, pairs = self.clock(), []
        late = lambda: self.clock() - began > BUDGET_S
        near = self._near(self.ctx)
        for base in near:
            for b in near:
                if b["name"] == base["name"] or (pairs and late()):
                    continue
                g = self.grasp(replace(self.ctx, tower=[base["name"]]), b["name"])
                if g:
                    pairs.append((g, base))
        pairs.sort(key=lambda p: -p[0][0])
        best = None
        for (p, block, probe), base in pairs[:MAX_PAIRS]:
            score = p
            if self.levels > 2 and len(near) > 2 and not (best and late()):
                SP._scene_after_place(probe)          # the probe's own copy: the scene once this block is up
                third = self.next_on_tower(probe) if len(probe.tower) == 2 else None
                if third is None:                     # ends at two levels: not an order for this height
                    continue
                score = p * (1 + (third[0] if third else 0))
            if best is None or score > best[0]:
                best = (score, base, block)
        if best:
            self.ctx.sess.append("stack_auto.jsonl", dict(event="chosen", base=best[1]["name"], second=best[2]["name"],
                                 expected_levels=round(1 + best[0], 2), seconds=round(self.clock() - began, 1)))
        elif pairs:
            raise NoTower(f"预演了所有顺序，这个摆位叠不到 {self.levels} 层，没有动手")
        return best and best[1:]

    @staticmethod
    def _near(ctx) -> list:
        return SP.order_blocks(ctx.scene)[:MAX_BLOCKS]


def blocks(ctx, levels: int, rescan):
    """Generator for the for_each loop. `rescan()` runs the script's scan step again and returns its result."""
    limits = RL.C.R["max_block_tilt_deg"]
    before, limits["stack"] = limits["stack"], STACK_TILT_DEG
    try:                                             # stays on while the script's own plan step runs in between
        yield from _blocks(ctx, levels, rescan)
    finally:
        limits["stack"] = before


def _blocks(ctx, levels: int, rescan):
    chooser, retries = Chooser(ctx, levels), 0
    while True:
        chosen = chooser.start()
        if chosen is None:
            return
        base, block = chosen
        yield base                                   # the plan step answers `base`: nothing moves
        if ctx.tower != [base["name"]]:
            return
        while True:
            height = len(ctx.tower)
            yield block
            if len(ctx.tower) == height:             # not put down on the tower: empty grasp, or refused
                break
            if len(ctx.tower) >= levels:
                return
            following = chooser.next_on_tower()
            if following is None:                    # nothing left that keeps clear of the tower: it stays
                ctx.sess.append("stack_auto.jsonl", dict(event="no_clear_grasp", tower=list(ctx.tower)))
                return
            block = following[1]
        if len(ctx.tower) > 1 or retries >= MAX_RETRIES:
            return
        retries += 1
        chooser.missed = dict(ctx.block or block)
        ctx.block = None
        ctx.tower.clear()                            # the scan names the blocks afresh
        if rescan() != "done":
            return
        SP.mark_noise(ctx.scene, MIN_VIEWS, MIN_SCORE)   # the scan step drops phantoms from the first scan only
