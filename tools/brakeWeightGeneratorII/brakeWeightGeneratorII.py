import pandas as pd
import numpy as np
from sklearn.model_selection import train_test_split
from sklearn.neural_network import MLPRegressor
from sklearn.preprocessing import StandardScaler

# Load and preprocess data
df = pd.read_csv(r'D:\Projects\data.csv', names=[
    'mark', 'tesla_brakelight', 'is_stable', 'TA_diff', 'ax', 'ay', 'az',
    'gx', 'gy', 'gz', 'acc_pitch_mean', 'timestamp', 'DT', 'dr_label', 'mark_event'],
    skipinitialspace=True, engine='python', on_bad_lines='skip')
df['gx'] *= np.pi / 180.0
df['gy'] *= np.pi / 180.0
df['gz'] *= np.pi / 180.0
df['acc_pitch_mean'] *= np.pi / 180.0

# Features and target - No TA_diff
X = df[['ax', 'ay', 'az', 'gx', 'gy', 'gz', 'acc_pitch_mean']].values
y = df['dr_label'].values

print(f"Full dataset: {len(df)} rows, {sum(y != 0)} brakes")

# Normalize features (MLP likes scaled inputs)
scaler = StandardScaler()
X_scaled = scaler.fit_transform(X)

# Split data
X_train, X_test, y_train, y_test = train_test_split(X_scaled, y, test_size=0.2, random_state=42)

# Train 2-layer MLP: 7 input → 8 hidden ReLU → 1 output linear
model = MLPRegressor(hidden_layer_sizes=(8,), activation='relu', solver='adam', alpha=0.01, 
                     learning_rate='adaptive', max_iter=1000, random_state=42, 
                     early_stopping=True, validation_fraction=0.1)
model.fit(X_train, y_train)

# Scale output so brakes avg -1
y_pred_test = model.predict(X_test)
brake_test = y_pred_test[y_test != 0.0]
if len(brake_test) > 0:
    scale_factor = -1.0 / brake_test.mean()
    print(f"Output scale factor: {scale_factor:.3f} (brakes now avg -1)")

# Extract weights
w_input_hidden = model.coefs_[0]  # 7x8
b_hidden = model.intercepts_[0]  # 8
w_hidden_output = model.coefs_[1]  # 8x1
b_output = model.intercepts_[1]  # 1

# Apply output scale
w_hidden_output *= scale_factor
b_output *= scale_factor

# Output Arduino-compatible format
print("\n// Arduino-compatible arrays")
print("const double w_input_hidden[7][8] = {")
for i in range(7):
    print("  {", end="")
    for j in range(8):
        print(f"{w_input_hidden[i][j]:.8f}", end=", " if j < 7 else "")
    print(" },")
print("};")
print("\nconst double b_hidden[8] = {")
for j in range(8):
    print(f"  {b_hidden[j]:.8f}", end=", " if j < 7 else "")
print("\n};")
print("\nconst double w_hidden_output[8] = {")
for j in range(8):
    print(f"  {w_hidden_output[j][0]:.8f}", end=", " if j < 7 else "")
print("\n};")
print(f"\nconst double b_output = {b_output[0]:.8f};")

# Save to file (Arduino-ready)
with open('mlp_weights_arduino.txt', 'w') as f:
    f.write("// Arduino-compatible arrays\n")
    f.write("const double w_input_hidden[7][8] = {\n")
    for i in range(7):
        f.write("  {")
        for j in range(8):
            f.write(f"{w_input_hidden[i][j]:.8f}")
            f.write(", " if j < 7 else "")
        f.write(" },\n")
    f.write("};\n")
    f.write("\nconst double b_hidden[8] = {")
    for j in range(8):
        f.write(f" {b_hidden[j]:.8f}")
        f.write(", " if j < 7 else "")
    f.write(" };\n")
    f.write("\nconst double w_hidden_output[8] = {")
    for j in range(8):
        f.write(f" {w_hidden_output[j][0]:.8f}")
        f.write(", " if j < 7 else "")
    f.write(" };\n")
    f.write(f"\nconst double b_output = {b_output[0]:.8f};")

# Final eval (corrected, no double-scale)
y_pred_test = model.predict(X_test)
brake_test = y_pred_test[y_test != 0.0]
non_test = y_pred_test[y_test == 0.0]
print(f"\nTest Eval - Brake mean: {brake_test.mean():.3f}, Non mean: {non_test.mean():.3f}, Non std: {non_test.std():.3f}")