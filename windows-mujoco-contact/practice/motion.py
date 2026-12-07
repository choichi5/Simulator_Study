def ramp(t, start, duration):
    return min(1.0, max(0.0, (t - start) / duration))

def command(t, mode):
    if mode == "push":
        jaw = 0.038 * ramp(t, 0.1, 0.4)
        x = 0.26 * ramp(t, 0.7, 1.5)
        return x, 0.0, jaw
    
    x = 0.16 * ramp(t, 0.3, 1.0)
    jaw = 0.038 * ramp(t, 1.5, 0.5)
    z = 0.12 * ramp(t, 2.3, 1.0)
    return x, z, jaw