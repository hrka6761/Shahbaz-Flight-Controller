# Multicopter Land Detector

The detector time-filters low vertical speed and low thrust for ground contact, then additionally requires low angular rate and near-minimum thrust for `maybe_landed` and `landed`. A valid ToF near-ground measurement shortens contact confirmation; missing ToF uses a longer confirmation interval. Freefall is tracked independently from low acceleration magnitude. Stale/invalid input clears all states. Landing state is informational; Commander remains responsible for disarming.
