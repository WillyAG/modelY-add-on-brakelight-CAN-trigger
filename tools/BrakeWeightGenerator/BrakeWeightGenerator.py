import pandas as pd
import numpy as np
from sklearn.model_selection import train_test_split
from sklearn.linear_model import Ridge

# Load and preprocess data
df = pd.read_csv(r'D:\Projects\data.csv', names=[
    'mark', 'tesla_brakelight', 'is_stable', 'TA_diff', 'ax', 'ay', 'az',
    'gx', 'gy', 'gz', 'acc_pitch_mean', 'timestamp', 'DT', 'dr_label', 'mark_event'],
    skipinitialspace=True, engine='python', on_bad_lines='skip')
df['gx'] *= np.pi / 180.0
df['gy'] *= np.pi / 180.0
df['gz'] *= np.pi / 180.0
df['acc_pitch_mean'] *= np.pi / 180.0

# Features and target - Raw, no TA_diff
X = df[['ax', 'ay', 'az', 'gx', 'gy', 'gz', 'acc_pitch_mean']].values
y = df['dr_label'].values

print(f"Full dataset: {len(df)} rows, {sum(y != 0)} brakes")

# Split data
X_train, X_test, y_train, y_test = train_test_split(X, y, test_size=0.2, random_state=42)

# Weighted fit: 150x weight on brakes
sample_weight = np.where(y_train != 0.0, 150.0, 1.0)

# Train with higher Ridge to shrink w7
model = Ridge(alpha=20.0)
model.fit(X_train, y_train, sample_weight=sample_weight)

# Set b=0 for zero baseline
model.intercept_ = 0.0
print("Applied b = 0.0 for baseline zero")

# Scale *only coefs* so brakes avg -1 (b stays 0)
y_pred_test = model.predict(X_test)
brake_test = y_pred_test[y_test != 0.0]
if len(brake_test) > 0:
    scale_factor = -1.0 / brake_test.mean()
    model.coef_ *= scale_factor  # Coefs only
    print(f"Coef scale factor: {scale_factor:.3f} (brakes now avg -1)")

# Output weights and bias (w1=ax to w7=pitch)
print("const double ", end="")
for i, w in enumerate(model.coef_, 1):
    print(f"w{i} = {w:.8f}", end=", " if i < len(model.coef_) else "")
print(f", b = {model.intercept_:.8f};")

# Save to file
with open('perceptron_weights_high_alpha_no_ta.txt', 'w') as f:
    f.write("const double ")
    for i, w in enumerate(model.coef_, 1):
        f.write(f"w{i} = {w:.8f}")
        f.write(", " if i < len(model.coef_) else "")
    f.write(f", b = {model.intercept_:.8f};")

# Final eval
y_pred_test = model.predict(X_test)
brake_test = y_pred_test[y_test != 0.0]
non_test = y_pred_test[y_test == 0.0]
print(f"\nTest Eval - Brake mean: {brake_test.mean():.3f}, Non mean: {non_test.mean():.3f}, Non std: {non_test.std():.3f}")