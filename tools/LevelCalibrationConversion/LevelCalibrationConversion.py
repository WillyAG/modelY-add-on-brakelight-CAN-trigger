# Probably won't need this anymore
# Simple Python converter for old calibration string to new format
# Input: comma-separated string like "0.195396,-0.284843,0.004817,0.000241,0.000452,0.002377,8.611828"
# Output: Modified string with accel_offset[2] -= old_gravity, and gravity=10.073078

old_string = input("Enter the old calibration string: ").strip()

# Parse the input
fields = old_string.split(',')
if len(fields) != 7:
    print("Error: Invalid input. Expected 7 comma-separated values.")
else:
    ao0 = float(fields[0])
    ao1 = float(fields[1])
    ao2_old = float(fields[2])
    go0 = float(fields[3])
    go1 = float(fields[4])
    go2 = float(fields[5])
    gravity_old = float(fields[6])

    # Modify ao2: ao2_new = ao2_old - gravity_old
    ao2_new = ao2_old - gravity_old

    # New gravity (from your latest cal)
    gravity_new = 10.073078

    # Build new string
    new_string = f"{ao0:.6f},{ao1:.6f},{ao2_new:.6f},{go0:.6f},{go1:.6f},{go2:.6f},{gravity_new:.6f}"

    print("\nNew calibration string (copy this):")
    print(new_string)
