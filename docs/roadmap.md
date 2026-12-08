# Roadmap

The current working baseline is [IK balance](../firmware/experiments/ik_balance/ik_balance.ino)
with all four feet planted. Progress toward walking depends on what the
rear-left foot does under load.

1. **Measure weight transfer.** Repeat the four-foot translation with marked
   feet and a fixed camera. Measure individual foot loads if the equipment
   is available, then estimate the center of mass in the standing posture.
2. **Verify three-foot support.** Find a repeatable shift that unloads the
   selected foot. Check that it lifts and lands slowly while the other
   three stay planted. Check flex, servo motion, and voltage under load
   before increasing travel.
3. **Run one controlled cycle.** Compile and check the crawl unloaded.
   After the single-foot tests pass, run a supported ground trial and log
   clearance, touchdown, translation, and any halt.
4. **Improve repeatability.** Measure servo command-to-angle curves per
   joint, revise the geometry model from measurements, and record body
   attitude on a calibrated incline. Investigate backlash, flex and PWM
   resolution if small moves continue to look jerky.
5. **Improve disturbance and fault handling.** Characterize vibration
   before tuning, design a recovery state and verify the hardware power
   disconnect. Add contact sensing if direct touchdown confirmation
   becomes a requirement.

[Current test procedure](testing.md) · [Maintainer handoff](handoff.md)
