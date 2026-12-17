#!/usr/bin/env python3
"""Make the hybrid LQR prompts (model_prompt_lqr_{base,update}.txt) from the C3
prompts (model_prompt_{base,update}.txt) of block_ramp, trifinger_LLM/jack and
every Wuji task: exact replacements of the text describing C3; the predicted-
states JSON contract itself is appended at runtime by query_LLM_lqr.py.
Rerun after editing a C3 prompt: python3 systems/llm/make_lqr_prompts.py"""
import re, sys
from pathlib import Path
REPO = Path(__file__).resolve().parents[2]

def apply(text, rules, name):
    for old, new in rules:
        if isinstance(old, re.Pattern):
            text, n = old.subn(new, text)
        else:
            n = text.count(old)
            text = text.replace(old, new)
        if n == 0:
            sys.exit(f"{name}: rule not found: {str(old)[:90]!r}")
    return text

# ---------------- Wuji ----------------
WUJI_LQR_SECTION = """HOW THE HYBRID LQR BEHAVES AND WHERE IT FAILS
The hybrid LQR is a time-varying feedback controller computed once per stage from your predicted states. It interpolates your predicted joint angles and object poses to its 0.05 s step. At each predicted state it selects nearby link hulls exactly as the contact model does: the closest one of four for the thumb, and the closest two of four for each other finger (nine finger–object candidates), plus the closest four pairs of the object's surface against the palm pieces. A selected pair is in contact when its signed distance is at most 1 mm; a touching pair slides when your predicted relative motion at it slides, and sticks otherwise. With those contact modes fixed, it linearizes the dynamics about your predicted states, maps deviations across each predicted contact change (made or broken) with saltation matrices, and computes joint torques that pull the object toward your subgoal over the whole 5 s. The OSC tracks its plan; after 5 s the stage ends and the hand holds until the next decision. It receives no instructions assigning guards, ordering contacts or keeping a finger still beyond what your predicted states contain.

Local model. Feedback acts only through the linearization about your predicted states and their contact modes. The controller cannot add a contact, a contact change, a guard or a regrasp that your prediction does not contain. If the real object departs from your prediction (a missed contact, a slip where you predicted sticking, a witness switch to another link or edge), the contact modes it was computed with are wrong, and its correction can be weak or point the wrong way. Check what the predicted contacts do on both sides of a plausible switch.

Prediction consistency. Predict motion the hand can actually produce. A link touches the object before the object moves; the object moves only while a link pushes it or the palm and first links support it; a sticking contact moves with the object; and the object stays supported throughout. Object motion with no predicted contact causing it, or a contact predicted through penetration, gives the controller a reference it cannot follow. Keeping the object on the hand is your planning priority; a feasible-looking prediction does not certify retention.

Model error. The LQR is exact only for its linearized, mode-fixed model. Even near your prediction, the simulated contact forces, slips and first motion can differ. A first impulse can carry the object past its last support before feedback corrects it. Choose geometry that tolerates one pusher acting alone, a late or missing contact, and extra travel beyond the target.

"""
WUJI_LQR_LIMITS = """HYBRID LQR LIMITATIONS ON EVERY CALL
The hybrid LQR linearizes the dynamics and contact geometry about your predicted states, with the contact modes (which selected link–object pairs touch, and whether each sticks or slides) fixed from them, and pulls the object toward your subgoal for 5 s. It cannot discover a contact, contact change or guard your prediction lacks. Witnesses can switch, a predicted contact may miss, and the object may slide, lift or tip away from your prediction; the feedback then uses the wrong contact modes and can come too late to catch an escaping object.

"""
COMMON_WUJI = [
    ("When C3 tracks a subgoal too close to the object's current position, its tracking cost can be near zero,",
     "When the subgoal is too close to the object's current position, the hybrid LQR's tracking cost can be near zero,"),
    ("Check that the contact is reachable and starts moving the object toward the subgoal within C3's current linearized model and short planning horizon. If the push depends on a later regrasp or contact outside that horizon,",
     "Check that the contact is reachable, that your predicted states make it before the object moves, and that it starts moving the object toward the subgoal. If the push depends on a later regrasp or a contact your 5 s prediction does not contain,"),
    ("(the fingers move under C3 after each reset)", "(the fingers move under the hybrid LQR after each reset)"),
    ("lines matching the format below, with no explanation or code fences.",
     "lines matching the format below, after the predicted-states JSON block of the runtime output contract, with no other explanation."),
]
WUJI_BASE = [
    ("You guide C3 over successive calls. Return one absolute 20-joint starting posture for the right Wuji hand and one intermediate pose per configured object. The hand resets, then C3 tracks your object subgoal over repeated solves while the joint-space OSC tracks C3’s plan.",
     "You guide a hybrid LQR controller over successive calls. Return one absolute 20-joint starting posture for the right Wuji hand, one intermediate pose per configured object, and the hand joint angles and object poses you predict over the next 5 s. The hand resets, then the hybrid LQR, linearized about your predicted states, pulls the object toward your subgoal for 5 s while the joint-space OSC tracks its plan."),
    (re.compile(r"HOW C3 BEHAVES AND WHERE IT FAILS\n.*?\n(?=CHOOSE THE STAGE)", re.S), WUJI_LQR_SECTION),
    ("- During C3 and the hold:", "- During the 5 s LQR stage and the hold:"),
    ("or moving away under C3 gives no reliable catch.", "or moving away under the LQR gives no reliable catch."),
    ("C3 starts from the settled posture.", "The hybrid LQR starts from the settled posture, your first predicted state."),
] + COMMON_WUJI
WUJI_UPDATE = [
    ("Choose the next physical hand reset and C3 object subgoal using the fresh observation.",
     "Choose the next physical hand reset, object subgoal and predicted hand and object states using the fresh observation."),
    (re.compile(r"C3 LIMITATIONS ON EVERY CALL\n.*?\n\n", re.S), WUJI_LQR_LIMITS),
] + COMMON_WUJI

# ---------------- TriFinger jack ----------------
JACK_CONTROL = """WHAT YOU CONTROL AND WHAT THE HYBRID LQR CONTROLS

After an external reset, the returned samples are the initial fingertip centers. Your predicted states (fingertip centers and object pose at every knot over the next 5 s) and your intermediate object pose define the stage. The hybrid LQR is computed once per stage from them: it interpolates your predicted states, resolves the configured contact pairs at every predicted state, marks a pair in contact when its signed distance is at most 1 mm and sticking or sliding from your predicted relative motion, linearizes the contact dynamics about your prediction with those modes fixed, maps deviations across predicted contact changes with saltation matrices, and computes time-varying feedback toward your intermediate pose for the whole 5 s. The OSC tracks the resulting fingertip plan; after 5 s the stage ends.

Your prediction is the contact schedule. The controller cannot discover a contact, a contact change, a release or a detour that your predicted states do not contain, and its feedback is accurate only near them. Do not rely on uncommanded waiting, acquisition order, fixed supporting fingers or release times that your predicted states do not show. Predict a physically consistent motion: each fingertip reaches its contact before the object responds, the object moves only while the contacts and the ground can produce that motion (unilateral normal forces within friction), and the final predicted state is a stable intermediate arrangement.

The contact model selects the closest face/feature associated with its configured contact pairs at each predicted state. Treat that selection as a constraint: if a predicted fingertip is nearest a different feature than the one you intend to push, the controller linearizes about the wrong contact. For curved geometry, use the actual nearest surface point and normal rather than inventing a planar face. When pair definitions are supplied, apply the selection rule at the correct pair/component level rather than assuming a single global nearest point.

Linearization about your predicted states can misrepresent changes in closest feature, normal, lever arm, or support when the executed motion departs from your prediction. Your samples, predicted states and target must tolerate modest deviations.

"""
JACK_STEP5 = """5. Test the predicted acquisition and its timing.
Compute actual free travel to first physical contact using the supplied fingertip radius/geometry. The required 0.013 m center-to-surface clearance is not the free surface gap. For a spherical fingertip outside an object, the minimum surface gap is center-to-object signed distance minus fingertip radius; an oblique or constrained approach can be longer.

Use supplied velocity, acceleration and input limits to check that each predicted fingertip motion to contact is feasible in its predicted time, and that the predicted object stays still until a contact acts on it. Check that the predicted object response is mechanically compatible with the predicted contacts (normals, lever arms, friction and ground reactions) and moves toward the INTERMEDIATE target, which the LQR's cost pulls toward; a predicted motion away from it must be brief and necessary. Use the supplied full objective when assessing that pull; do not infer it from angular error alone when its costs differ.

A later-joining finger is acceptable if earlier contacts can already make useful progress and your predicted states show it joining. Do not count a useful eventual contact as an initiation mechanism. If this test fails, change the samples, the predicted states, the stable target, or all of them. Merely making the target numerically closer does not fix a wrong normal or inadequate lever arm.

"""
JACK_BASE = [
    ("Choose one intermediate pose per configured object and three simultaneous fingertip samples for C3. Choose the poses and samples as one proposal.",
     "Choose one intermediate pose per configured object, three simultaneous fingertip samples, and the fingertip and object states you predict over the next 5 s for the hybrid LQR controller. Choose the poses, samples and predicted states as one proposal."),
    ("1. The samples expose physically useful contacts that the configured C3 model can actually represent and acquire.",
     "1. The samples expose physically useful contacts that the configured contact model can actually represent, and your predicted states acquire them before the object moves."),
    ("2. The intermediate targets give C3 a credible local incentive to initiate useful motion and continue toward stable intermediate arrangements.",
     "2. Your predicted states describe a physically consistent motion from the samples toward stable intermediate arrangements, so the hybrid LQR linearized about them has a useful reference."),
    ("A physically possible push alone is insufficient if the controller cannot see its benefit or instead favors an easier, unproductive motion.",
     "A physically possible push alone is insufficient if your predicted states do not contain it consistently or the controller's cost favors an easier, unproductive motion."),
    ("(the fingertips reposition to your samples and then C3 runs)", "(the fingertips reposition to your samples and then the hybrid LQR runs)"),
    ("keep it undisturbed throughout reset and C3 execution. This completion metric does not define C3's optimization cost; use the supplied controller cost when assessing its incentives.",
     "keep it undisturbed throughout reset and execution. This completion metric does not define the LQR's cost; use the supplied controller cost when assessing its pull."),
    (re.compile(r"WHAT YOU CONTROL AND WHAT C3 CONTROLS\n.*?\n(?=MODEL AND WORKSPACE CONSTRAINTS)", re.S), JACK_CONTROL),
    ("C3 plans with three translating spherical fingertips.", "The hybrid LQR models three translating spherical fingertips."),
    ("4. Determine which contacts C3 actually receives.", "4. Determine which contacts your predicted states give the controller."),
    ("An imagined detour around the nearest feature is not a command C3 receives.",
     "A detour around the nearest feature exists only if your predicted states contain it."),
    ("A geometrically designated idle/support finger is not guaranteed to stay fixed under C3.",
     "A geometrically designated idle/support finger stays near its predicted states only through feedback."),
    (re.compile(r"5\. Test whether the first solve has a useful incentive\.\n.*?\n(?=6\. Test continued local progress)", re.S), JACK_STEP5),
    ("Determine whether C3 still has a locally useful action toward the same target.",
     "Determine whether your predicted states remain mechanically consistent there and still move the object toward the same target."),
    ("A stage requiring a later deliberate retreat, wraparound, or contact replacement needs evidence that C3's local model and objective can motivate it. Otherwise choose",
     "A stage requiring a later deliberate retreat, wraparound, or contact replacement must contain it in your predicted states within the 5 s. Otherwise choose"),
    ("If an evaluator is available, run the actual configured C3 from the proposed samples and current state over several replans, with reset handled consistently. Inspect applied first controls,",
     "If an evaluator is available, run the actual hybrid LQR from the proposed samples, predicted states and current state, with reset handled consistently. Inspect applied controls,"),
    ("An optimized prediction, a single feasible wrench, or a successful solve status alone does not demonstrate closed-loop progress.",
     "A consistent-looking prediction, a single feasible wrench, or a computed LQR alone does not demonstrate closed-loop progress."),
    ("can credibly pursue through repeated C3 updates without another external reposition or strategic decision.",
     "can credibly reach within the 5 s stage without another external reposition or strategic decision."),
    ("account for that evolution before evaluating C3 from the samples.", "account for that evolution in your first predicted states."),
    ("Do not claim a guarantee for unknown future C3 trajectories;", "Do not claim a guarantee for the executed motion;"),
    ("Return exactly {response line count} lines matching the format below, with no explanation, extra fields, labels beyond those required, or code fences.",
     "After the predicted-states JSON block of the runtime output contract, return exactly {response line count} lines matching the format below, with no explanation, extra fields, or labels beyond those required."),
]
JACK_UPDATE = [
    ("Select the next intermediate pose per configured object and simultaneous three-fingertip sample set for C3.",
     "Select the next intermediate pose per configured object, simultaneous three-fingertip sample set, and predicted fingertip and object states for the hybrid LQR."),
    ("The target is a tracking reference across repeated solves, not a claimed endpoint at a fixed time. Choose a sample-target pair that gives C3 a credible reason to start and continue a useful stage on a route to the labeled goal.",
     "The target is the LQR's tracking reference over the 5 s stage, and your predicted states are the motion it is linearized about. Choose samples, predicted states and target that describe a credible, physically consistent stage on a route to the labeled goal."),
    ("(the fingertips reposition to your samples and then C3 runs)", "(the fingertips reposition to your samples and then the hybrid LQR runs)"),
    ("C3 starts at the returned centers, optimizes approximately 0.09 s with a locally linearized complementarity model, applies the first control, and replans. You choose targets and reset samples, not trajectories or contact schedules. The configured implementation attempts contact with its closest selected features. Nearby geometry, a feasible push, and repeated replanning do not by themselves establish a useful local incentive.",
     "The hybrid LQR starts at the returned centers. It is computed once per stage from your predicted states: the configured contact pairs resolved and their modes (in contact within 1 mm; sticking or sliding) fixed at every predicted state, the dynamics linearized about them, saltation matrices at predicted contact changes, and time-varying feedback toward your target for 5 s. You choose targets, reset samples and the predicted motion, which is the contact schedule: the controller cannot add contacts or contact changes your prediction lacks. The contact model selects its closest features at each predicted state. Nearby geometry and a feasible push do not by themselves make a prediction the hand can follow."),
    ("- C3 did not initiate acquisition, or acquisition consumed the available local horizon without visible benefit.",
     "- The fingertips did not acquire the predicted contacts, or acquired them later or elsewhere than predicted."),
    ("More time is plausible for a slow productive stage; it does not by itself repair persistent horizon-induced inaction.",
     "More time is plausible for a slow productive stage; it does not by itself repair a predicted motion the hand cannot produce."),
    ("Do not assume C3 will bypass the closest feature to reach a preferred one.",
     "Do not assume the controller will bypass the closest feature to reach a preferred one."),
    ("Do not assume designated support/idle fingers remain fixed or that C3 follows an imagined order.",
     "Designated support/idle fingers stay near their predicted states only through feedback, and the contact order is the one your predicted states contain."),
    ("Use supplied velocities, acceleration, speed/input limits, and prediction discretization to assess acquisition plus object response within approximately 0.09 s.",
     "Use supplied velocities, acceleration, and speed/input limits to check that your predicted acquisition and object response are feasible in their predicted times."),
    (re.compile(r"Check whether an initiating action improves the INTERMEDIATE objective.*?does not establish initiation\.", re.S),
     "Check that the predicted object motion is mechanically consistent with the predicted contacts (normals, lever arms, friction, ground reactions) and moves toward the INTERMEDIATE target, which the LQR's cost pulls toward; a predicted motion away from it must be brief and necessary. Use supplied costs and penalties; the completion metric is not necessarily the controller cost."),
    ("Check representative later configurations under the SAME target for closest-feature changes, loss of leverage, opposing contacts, workspace limits, or another local stall. A successful first increment does not prove the full milestone is locally pursuable. Reject stages requiring a later strategic contact maneuver that the horizon and objective have no credible reason to discover.",
     "Check representative later predicted states for closest-feature changes, loss of leverage, opposing contacts, or workspace limits. A successful first increment does not prove the full milestone is reachable. Every later contact maneuver the stage needs must appear in your predicted states within the 5 s."),
    ("If available, evaluate the actual configured C3 over multiple replans from the proposed samples and reset-consistent object state. Inspect first controls,",
     "If available, evaluate the actual hybrid LQR from the proposed samples, predicted states and reset-consistent object state. Inspect controls,"),
    ("Choose the farthest useful stable milestone that remains locally actionable without another reset or strategic decision.",
     "Choose the farthest useful stable milestone your predicted states can reach within 5 s without another reset or strategic decision."),
    ("Return exactly {response line count} lines matching the format below. Include no explanation, extra fields, or code fences.",
     "After the predicted-states JSON block of the runtime output contract, return exactly {response line count} lines matching the format below. Include no explanation or extra fields."),
]

# ---------------- block_ramp ----------------
RAMP_COMMON = [
    ("You select one end-effector sample and one object subgoal for C3, a contact-implicit MPC controller with locally linearized geometry and a 0.25–0.5 s horizon. Supply the longer-horizon geometric reasoning that C3 lacks.",
     "You select one end-effector sample, one object subgoal, and the end-effector and cube states you predict over the next 5 s for a hybrid LQR controller. It linearizes the contact dynamics about your predicted states, with the contact modes (which pairs touch, sticking or sliding) taken from them, and pulls the cube toward your subgoal for 5 s. Supply the geometric and contact reasoning it lacks: it cannot discover a contact or contact change that your prediction does not contain."),
    ("(the end effector repositions to your sample and then C3 runs)", "(the end effector repositions to your sample and then the hybrid LQR runs)"),
    ("C3 will always attempt to contact the nearest face to the chosen sample, so ensure that the chosen end-effector position is sufficiently close to the face of desired contact. Pick a sample that will be robust to bad C3 solutions, model error, or other minor disturbances.",
     "The controller's contact model resolves the face nearest the end effector at each predicted state, so keep the sample and every predicted end-effector position nearest the face of desired contact. Pick a sample and predicted states that are robust to model error, linearization error, or other minor disturbances."),
    ("Keep this maneuver active across MPC updates until completion or evidence that it needs revision.",
     "Predict this maneuver over the whole 5 s stage, holding the final state once it is complete."),
    ("Return exactly three lines with finite numbers and a normalized quaternion:",
     "Return the predicted-states JSON block, then exactly three lines with finite numbers and a normalized quaternion:"),
]
RAMP_BASE = RAMP_COMMON + [
    ("Choose the sample and subgoal together so that C3’s immediate pursuit produces the first required motion. Do not give it a target beyond an obstacle or contact change and expect it to discover the detour.",
     "Choose the sample, subgoal and predicted states together so that the predicted motion produces the first required motion. Do not give it a target beyond an obstacle or contact change unless your predicted states contain the detour or contact change."),
]
RAMP_UPDATE = RAMP_COMMON + [
    ("check that the subgoal is kinematically feasible and that the sample location enables C3 to make progress towards the subgoal.",
     "check that the subgoal is kinematically feasible and that the sample location and predicted states enable the hybrid LQR to make progress towards the subgoal."),
]

# (directory, C3 prompt prefix, LQR prompt prefix, kind, rules)
jobs = []
for d in ["examples/wuji"] + [f"examples/wuji/{o}/{s}" for o in ("cube", "jack", "rod") for s in ("palm_up", "palm_down")]:
    jobs += [(d, "model_prompt_", "model_prompt_lqr_", "base", WUJI_BASE),
             (d, "model_prompt_", "model_prompt_lqr_", "update", WUJI_UPDATE)]
# The Wuji table scene (query_wuji --grasp=table swaps model_prompt_* for
# model_prompt_table_*).
jobs += [("examples/wuji", "model_prompt_table_", "model_prompt_table_lqr_", "base", WUJI_BASE),
         ("examples/wuji", "model_prompt_table_", "model_prompt_table_lqr_", "update", WUJI_UPDATE)]
for d, rules in (("examples/trifinger_LLM/jack", (JACK_BASE, JACK_UPDATE)),
                 ("examples/sampling_c3/block_ramp", (RAMP_BASE, RAMP_UPDATE))):
    jobs += [(d, "model_prompt_", "model_prompt_lqr_", "base", rules[0]),
             (d, "model_prompt_", "model_prompt_lqr_", "update", rules[1])]
for d, prefix, lqr_prefix, kind, rules in jobs:
    src = REPO / d / f"{prefix}{kind}.txt"
    out = REPO / d / f"{lqr_prefix}{kind}.txt"
    text = apply(src.read_text(), rules, str(src))
    leftover = [l for l in text.splitlines() if "C3" in l]
    out.write_text(text)
    print(out.relative_to(REPO), "C3 left:", len(leftover))
    for l in leftover: print("   ", l[:160])
