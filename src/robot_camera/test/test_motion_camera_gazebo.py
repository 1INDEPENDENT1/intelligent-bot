"""Exercise the actual controls and public images on a single simulated robot."""


def test_circuit(motion):
    motion.ready()
    motion.circuit()
    motion.finish(["ready", "circuit"])


def test_pitch(motion):
    motion.ready()
    motion.pitch()
    motion.finish(["ready", "pitch"])


def test_approach(motion):
    motion.ready()
    motion.approach()
    motion.finish(["ready", "approach"])


def test_combined(motion):
    motion.ready()
    motion.pitch()
    motion.circuit()
    motion.approach()
    motion.finish(["ready", "pitch", "circuit", "approach"])
