import pandas as pd
import numpy as np
from sklearn.model_selection import train_test_split
from sklearn.linear_model import LinearRegression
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

# Filter data
braking = df[df['dr_label'] != 0.0]
non_braking = df[df['dr_label'] == 0.0].sample(frac=0.2, random_state=42)
filtered_df = pd.concat([braking, non_braking])

# Features and target
X = filtered_df[['ax', 'ay', 'az', 'gx', 'gy', 'gz', 'acc_pitch_mean', 'TA_diff']].values
y = filtered_df['dr_label'].values

# Normalize features
scaler = StandardScaler()
X_scaled = scaler.fit_transform(X)

# Split data
X_train, X_test, y_train, y_test = train_test_split(X_scaled, y, test_size=0.2, random_state=42)

# Train model
model = LinearRegression()
model.fit(X_train, y_train)

# Output weights and bias in Arduino format
print("const double ", end="")
for i, w in enumerate(model.coef_, 1):
    print(f"w{i} = {w:.8f}", end=", " if i < len(model.coef_) else "")
print(f", b = {model.intercept_:.8f};")

# Save to file
with open('perceptron_weights.txt', 'w') as f:
    f.write("const double ")
    for i, w in enumerate(model.coef_, 1):
        f.write(f"w{i} = {w:.8f}")
        f.write(", " if i < len(model.coef_) else "")
    f.write(f", b = {model.intercept_:.8f};")