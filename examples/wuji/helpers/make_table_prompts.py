#!/usr/bin/env python3
"""Regenerate the palm-down table scene's LLM prompts from the palm-up ones.
  python3 examples/wuji/helpers/make_table_prompts.py
Reads examples/wuji/model_prompt_{base,update,pd_base,pd_update,pd_spline_base,
pd_spline_update}.txt and writes model_prompt_table_<same>.txt: a SCENE
paragraph before (CURRENT) INPUT, a NO CROSSED FINGERS paragraph before
(RESET AND) OUTPUT, and the palm-up support and retention sentences rewritten
for the cube resting on the table (PALM_DOWN). Fails, writing nothing, if a sentence it rewrites is no
longer in its prompt: rerun after editing the palm-up prompts, and update
REPLACE when a sentence changes."""
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
SCENE = (
    "SCENE\n"
    "The hand is mounted PALM DOWN above a flat table whose top is the plane world z = 0. "
    "The 4 cm cube rests on the table under the hand, centered at z = 0.02 m when flat. "
    "Its top face is about 5.4 cm below the palm, "
    "and the fingers reach down around its side faces. Gravity holds the cube on the table: "
    "with every finger released it stays where it is, so the fingers need not support it "
    "and may all move at once. The table is an obstacle for every link; do not drive any "
    "link into it. The hand's world pose is given in the hand details (hand_world_xyz, "
    "hand_world_rpy): world = hand_world_pose * mount(mount_rpy) * wrist, so wrist-frame "
    "coordinates must go through both transforms before comparison with world poses; the "
    "palm faces world -z and the fingers point toward world -y.\n\n")
NO_CROSSED = (
    "NO CROSSED FINGERS: The selected joint sample must NOT have any finger crossing over another "
    "finger (no finger passing over, under or across a neighboring finger; no interlaced or stacked "
    "fingers), and must NOT have any finger crossing over the cube (no finger reaching over the top "
    "of the cube or across it to its far side). Each finger stays in its own lane and acts on the "
    "cube from its own side. Replace any candidate posture that violates this.\n\n")
STABLE = ("target a stable rest on the palm and first links with zero roll/pitch",
          "target a stable rest flat on the table with zero roll/pitch")
PALM_CONTACTS = ("allows palm and existing contacts without deepening existing penetration",
                 "allows existing contacts without deepening existing penetration")
# Palm down, the table supports the cube: it is lost by leaving the fingers'
# reach, not by falling off the hand. Applied where present (also used by the
# palm_down task folders' prompts).
PALM_DOWN = [
    ("Keeping the cube on the hand is your planning priority",
     "Keeping the cube under the hand, within the fingers' reach, is your planning priority"),
    ("can carry the cube past its last support before correction",
     "can carry the cube out of the fingers' reach before correction"),
    ("can carry the cube past its last support.", "can carry the cube out of the fingers' reach."),
    ("If the cube is near the edge of support or finger reach,", "If the cube is near the edge of finger reach,"),
    ("load-bearing support, slip guard", "slip guard"),
    ("can catch the cube before support is lost", "can catch the cube before it leaves the fingers' reach"),
    ("pinch the cube, disturb support, or exceed reach", "pinch the cube or exceed reach"),
    ("can send the cube off the hand before", "can push the cube out of reach before"),
    ("- During reset: locate the actual palm/first-link support under the tilted cube and the nearest exposed "
     "boundary. Trace the sweep of all moving supports and guards from the measured posture. If the same reset "
     "withdraws the last support or opens the escape side",
     "- During reset: locate the cube on the table and the nearest boundary of the fingers' reach. Trace the sweep "
     "of all moving guards from the measured posture. If the same reset withdraws the last guard or opens the "
     "escape side"),
    ("a much smaller accepted disturbance can lose the cube.",
     "a much smaller accepted disturbance can push the cube out of reach."),
    ("Which surface intercepts it, at what height, and while what palm or first-link support remains? Compare "
     "travel to interception with travel to loss of support in the same direction. A fingertip beyond the palm "
     "edge,",
     "Which surface intercepts it, and at what height? Compare travel to interception with travel out of the "
     "fingers' reach in the same direction. A fingertip beyond that reach,"),
    ("prefer support already beneath the cube and an inward-directed first push",
     "prefer a guard already beside the cube and an inward-directed first push"),
    ("has an open route off the hand.", "has an open route out of the fingers' reach."),
    ("change the subgoal to a supported recovery within reach", "change the subgoal to a recovery within reach"),
    ("choose the most support-preserving feasible posture", "choose the most guarded feasible posture"),
    ("Recover first if support or reach is at risk.", "Recover first if reach is at risk."),
    ("complementary push, support, guard or stop", "complementary push, guard or stop"),
    ("could a support withdraw or a blocked finger", "could a guard withdraw or a blocked finger"),
    ("intercept the cube BEFORE support is lost", "intercept the cube BEFORE it leaves the fingers' reach"),
    ("an inward recovery or a support-preserving stage", "an inward recovery or a guarded stage"),
    ("When history shows a near-fall, change the contact or support geometry",
     "When history shows a near-loss, change the contact or guard geometry"),
    ("a different reachable link, face patch or support arrangement",
     "a different reachable link, face patch or guard arrangement"),
    ("a different useful contact or support arrangement", "a different useful contact or guard arrangement"),
    ("at what height and before which support edge", "at what height and before the cube leaves the fingers' reach"),
    ("offers the same push, support and escape path", "offers the same push, guards and escape path"),
    ("choose a supported recovery subgoal", "choose a recovery subgoal"),
    ("Preserve load-bearing blocks where", "Preserve guarding blocks where"),
    ("If every feasible change would cost the cube its support, prioritize retention.",
     "If every feasible change would push the cube out of reach, prioritize retention."),
    ("Keep effective supporting fingers where they are.", "Keep effective guarding fingers where they are."),
    ("preserve support if it is the only feasible option", "choose the most guarded feasible posture if that is the only option"),
    ("Make the target posture self-sufficient: it must itself put palm/first-link support under the tilted cube "
     "and guard the nearest exposed boundary. If the target leaves the escape side open or provides no support of "
     "its own,",
     "Make the target posture self-sufficient: it must itself guard the nearest boundary of the fingers' reach "
     "around the cube on the table. If the target leaves the escape side open,"),
    ("does the target itself supply support and an escape guard,", "does the target itself supply an escape guard,"),
    ("(push, support, guard or clearance)", "(push, guard or clearance)"),
    (", which guard intercepts the likely escape, and which links carry the cube.",
     ", and which guard intercepts the likely escape."),
    ("Give every load-bearing finger an explicit support placement.",
     "Give every guarding finger an explicit placement."),
]
REPLACE = {
    "base": [
        ("The palm independently uses the closest five of twenty cube points (corners and edge midpoints) "
         "against the palm pieces.",
         "The table independently uses the closest four of the cube's eight corners against the table top."),
        STABLE, PALM_CONTACTS,
    ],
    "update": [],
    "pd_base": [STABLE, PALM_CONTACTS],
    "pd_update": [],
    "pd_spline_base": [STABLE, PALM_CONTACTS],
    "pd_spline_update": [],
}


def palm_down(text):
    """The PALM_DOWN rewrites present in text, and any palm-up phrase left."""
    for old, new in PALM_DOWN:
        text = text.replace(old, new)
    left = [p for p in ("off the hand", "on the hand", "first-link support", "support is lost", "near-fall",
                        "support edge", "load-bearing", "its support", "supporting fingers", "preserve support")
            if p in text]
    return text, left


def main():
    out, missing = {}, []
    for kind, pairs in REPLACE.items():
        text = (ROOT / f"model_prompt_{kind}.txt").read_text()
        for old, new in pairs:
            if text.count(old) != 1:
                missing.append(f"model_prompt_{kind}.txt: {old[:70]}...")
                continue
            text = text.replace(old, new)
        text, left = palm_down(text)
        missing.extend(f"model_prompt_{kind}.txt: palm-up phrase left: {p}" for p in left)
        for heading in ("\nINPUT\n", "\nCURRENT INPUT\n"):
            if heading in text:
                text = text.replace(heading, "\n" + SCENE + heading[1:], 1)
        for heading in ("\nRESET AND OUTPUT\n", "\nOUTPUT\n"):
            if heading in text:
                text = text.replace(heading, "\n" + NO_CROSSED + heading[1:], 1)
                break
        if SCENE not in text or NO_CROSSED not in text:
            missing.append(f"model_prompt_{kind}.txt: no INPUT or OUTPUT heading")
        out[kind] = text
    if missing:
        sys.exit("Not found (exactly once), nothing written:\n  " + "\n  ".join(missing))
    for kind, text in out.items():
        path = ROOT / f"model_prompt_table_{kind}.txt"
        path.write_text(text)
        print("wrote", path.relative_to(ROOT.parents[1]))


if __name__ == "__main__":
    main()
