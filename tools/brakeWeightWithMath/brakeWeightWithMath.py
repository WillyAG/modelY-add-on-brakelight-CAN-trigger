import torch
import torch.nn as nn
import numpy as np
import pandas as pd

# Config (tuned for your calib/units)
g_eff = 1.02  # Residual effective g from sample mag (m/s²)
csv_path = r'D:\Projects\data.csv'
n_synth = 5000
phys_weight = 0.5  # Tune 0.0-1.0; lower if phys conflicts
label_weight = 100.0  # High for your -1 events
zero_weight = 10.0  # For real no-thrust

# Load all real data
df = pd.read_csv(csv_path, header=None, na_values='')
df.columns = ['mark_data', 'brake_real', 'is_stable', 'TA_diff', 'ax', 'ay', 'az',
              'gx', 'gy', 'gz', 'acc_pitch_mean', 'timestamp', 'DT', 'label', 'mark_event']
your_data = df[df['is_stable'] == 1].copy()  # All stable points
your_inputs = your_data[['ax', 'ay', 'az']].values
your_labels = your_data['label'].values
num_labels = np.sum(your_labels != 0)
print(f"Loaded {len(your_inputs)} real samples ({num_labels} non-zero labels)")

# Synthetic (mimic residual leak with g_eff, pure pitch for prior)
np.random.seed(42)
theta_true = np.random.uniform(-np.pi/18, np.pi/18, n_synth)  # ±10° tilts
a_x_real_synth = np.random.uniform(-1, 1, n_synth)
# Anchors: 20% at -1, 20% near -0.7
num_each = int(0.2 * n_synth)
all_indices = np.arange(n_synth)
indices_neg1 = np.random.choice(all_indices, num_each, replace=False)
remaining = np.setdiff1d(all_indices, indices_neg1)
indices_neg07 = np.random.choice(remaining, num_each, replace=False)
a_x_real_synth[indices_neg1] = -1.0
a_x_real_synth[indices_neg07] = -0.7 + np.random.normal(0, 0.05, num_each)

# Generate measurements: ax_meas = a_x_real - g_eff * sin(theta_true)  [gravity comp = -g sinθ]
a_x_meas_synth = a_x_real_synth - g_eff * np.sin(theta_true) + np.random.normal(0, 0.05, n_synth)
a_y_synth = np.random.normal(0, 0.1, n_synth)  # Add some roll-like noise
a_z_synth = g_eff * np.cos(theta_true) + np.random.normal(0, 0.05, n_synth)  # Residual z comp
synth_inputs = np.column_stack([a_x_meas_synth, a_y_synth, a_z_synth])
synth_labels = a_x_real_synth

# Combine
inputs = np.vstack([synth_inputs, your_inputs])
labels = np.hstack([synth_labels, your_labels])
is_synth = np.zeros(len(inputs), dtype=bool)
is_synth[:n_synth] = True
is_nonzero_label = np.zeros(len(inputs), dtype=bool)
is_nonzero_label[n_synth + (your_labels != 0)] = True  # Real non-zero

# Normalization
mean_i = inputs.mean(axis=0)
std_i = inputs.std(axis=0) + 1e-8
inputs_norm = (inputs - mean_i) / std_i
mean_l = labels.mean()
std_l = labels.std() + 1e-8
labels_norm = (labels - mean_l) / std_l

X = torch.tensor(inputs_norm, dtype=torch.float32)
y_norm = torch.tensor(labels_norm, dtype=torch.float32).unsqueeze(1)
# For weighting
labels_t = torch.tensor(labels, dtype=torch.float32).unsqueeze(1)
is_synth_t = torch.tensor(is_synth, dtype=torch.float32)
is_nonzero_t = torch.tensor(is_nonzero_label, dtype=torch.float32)

# Model (unchanged)
class PhysicsMLP(nn.Module):
    def __init__(self):
        super().__init__()
        self.fc1 = nn.Linear(3, 32)
        self.fc2 = nn.Linear(32, 16)
        self.fc3 = nn.Linear(16, 1)
        self.relu = nn.ReLU()
        nn.init.xavier_uniform_(self.fc1.weight)
        nn.init.xavier_uniform_(self.fc2.weight)
        nn.init.xavier_uniform_(self.fc3.weight)

    def forward(self, x):
        x = self.relu(self.fc1(x))
        x = self.relu(self.fc2(x))
        return self.fc3(x)

model = PhysicsMLP()
criterion = nn.MSELoss(reduction='none')
optimizer = torch.optim.Adam(model.parameters(), lr=0.001)

# Weighted data loss (fixed: all 1D for masking)
def weighted_data_loss(pred_norm, y_norm, is_synth_t, is_nonzero_t, labels_t):
    unweighted = criterion(pred_norm, y_norm).squeeze(-1)  # [N,1] -> [N]
    weights = torch.ones_like(unweighted)  # [N]
    # Masks to 1D
    synth_mask_1d = is_synth_t.bool()  # [N]
    real_zero_mask = (~synth_mask_1d) & (torch.abs(labels_t.squeeze(-1)) < 0.1)  # [N]
    nonzero_mask_1d = is_nonzero_t.bool()  # [N]
    # Apply weights
    weights[synth_mask_1d] = 1.0  # Synth low
    weights[real_zero_mask] = zero_weight
    weights[nonzero_mask_1d] = label_weight  # Events high
    return (unweighted * weights).mean()

# Physics loss (robust: positive mask, no ~ indexing)
def physics_loss(model, X, mean_i_t, std_i_t, mean_l_t, std_l_t, g_eff):
    pred_norm = model(X)
    ax_real_est = pred_norm * std_l_t + mean_l_t
    ax_meas = (X[:, 0:1] * std_i_t[0] + mean_i_t[0]).squeeze(-1)  # [N]
    ay = (X[:, 1:2] * std_i_t[1] + mean_i_t[1]).squeeze(-1)  # [N]
    az = (X[:, 2:3] * std_i_t[2] + mean_i_t[2]).squeeze(-1)  # [N]
    mag = torch.sqrt(ax_meas**2 + ay**2 + az**2)  # [N]
    denom = torch.sqrt(ay**2 + az**2 + 1e-8)  # [N]
    theta_est = torch.atan2(-ax_meas, denom)  # [N]
    sin_theta = torch.sin(theta_est)  # [N]
    phys_pred = ax_real_est.squeeze(-1) - g_eff * sin_theta  # [N]
    phys_target = ax_meas  # [N]
    unweighted_phys = criterion(phys_pred.unsqueeze(-1), phys_target.unsqueeze(-1)).squeeze(-1)  # [N]
    # Positive mask for low-accel only
    low_accel_mask = (torch.abs(ax_meas) < 0.5) & (mag < 1.5 * g_eff)  # [N] bool
    masked_phys = torch.zeros_like(unweighted_phys)  # [N]
    masked_phys[low_accel_mask] = unweighted_phys[low_accel_mask]
    return masked_phys.mean()

mean_i_t = torch.tensor(mean_i, dtype=torch.float32)
std_i_t = torch.tensor(std_i, dtype=torch.float32)
mean_l_t = torch.tensor(mean_l, dtype=torch.float32)
std_l_t = torch.tensor(std_l, dtype=torch.float32)

# Train
for epoch in range(1000):  # More epochs for sparse labels
    pred_norm = model(X)
    data_loss = weighted_data_loss(pred_norm, y_norm, is_synth_t, is_nonzero_t, labels_t)
    phys_loss_val = physics_loss(model, X, mean_i_t, std_i_t, mean_l_t, std_l_t, g_eff)
    total_loss = data_loss + phys_weight * phys_loss_val
    optimizer.zero_grad()
    total_loss.backward()
    optimizer.step()
    if epoch % 200 == 0:
        print(f'Epoch {epoch}, Data: {data_loss.item():.6f}, Phys: {phys_loss_val.item():.6f}, Total: {total_loss.item():.6f}')

# Evaluate
your_X_norm = torch.tensor((your_inputs - mean_i) / std_i, dtype=torch.float32)
with torch.no_grad():
    your_est_norm = model(your_X_norm)
    your_ax_real_est = your_est_norm * std_l + mean_l
    all_mse = criterion(torch.tensor(your_ax_real_est), torch.tensor(your_labels).unsqueeze(1)).mean().item()
    nonzero_mask = your_labels != 0
    if np.sum(nonzero_mask) > 0:
        nz_mse = criterion(your_ax_real_est[nonzero_mask], torch.tensor(your_labels[nonzero_mask]).unsqueeze(1)).mean().item()
    else:
        nz_mse = 0
    print(f'Overall MSE on real data: {all_mse:.6f} m/s²')
    print(f'Non-zero label MSE: {nz_mse:.6f} m/s² (aim <0.05)')
    # Near -0.7 detection
    near_07 = np.where(np.abs(your_ax_real_est.numpy().flatten() + 0.7) < 0.05)[0]
    print(f'Estimated points near -0.7 m/s² (indices): {near_07}')

# Weights (same format)
print("\n=== WEIGHTS FOR C++ ===")
w1 = model.fc1.weight.data.numpy().flatten()
b1 = model.fc1.bias.data.numpy().flatten()
print(f"const float fc1_weights[96] = {{{np.array2string(w1, precision=6, separator=', ', max_line_width=100).strip('[]')}}};")
print(f"const float fc1_bias[32] = {{{np.array2string(b1, precision=6, separator=', ', max_line_width=100).strip('[]')}}};")
w2 = model.fc2.weight.data.numpy().flatten()
b2 = model.fc2.bias.data.numpy().flatten()
print(f"const float fc2_weights[512] = {{{np.array2string(w2, precision=6, separator=', ', max_line_width=100).strip('[]')}}};")
print(f"const float fc2_bias[16] = {{{np.array2string(b2, precision=6, separator=', ', max_line_width=100).strip('[]')}}};")
w3 = model.fc3.weight.data.numpy().flatten()
b3 = model.fc3.bias.data.numpy().flatten()
print(f"const float fc3_weights[16] = {{{np.array2string(w3, precision=6, separator=', ').strip('[]')}}};")
print(f"const float fc3_bias[1] = {{{b3[0]:.6f}}};")
print(f"const float mean_i[3] = {{{mean_i[0]:.6f}, {mean_i[1]:.6f}, {mean_i[2]:.6f}}};")
print(f"const float std_i[3] = {{{std_i[0]:.6f}, {std_i[1]:.6f}, {std_i[2]:.6f}}};")
print(f"const float mean_l = {mean_l:.6f};")
print(f"const float std_l = {std_l:.6f};")

torch.save(model.state_dict(), 'ax_real_calib.pth')