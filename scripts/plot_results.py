import pandas as pd
import matplotlib.pyplot as plt
import matplotlib.gridspec as gridspec
import sys

# ================================================================
# Load CSV
# ================================================================
try:
    df = pd.read_csv('sim_results.csv')
    print(f"Loaded {len(df)} rows from sim_results.csv")
except FileNotFoundError:
    print("ERROR: sim_results.csv not found. Run simulation_output first.")
    sys.exit(1)

scenarios = df['scenario'].unique()
print(f"Scenarios found: {list(scenarios)}")

# State names for plot labels
STATE_NAMES = {0:'INIT', 1:'READY', 2:'RUNNING', 3:'ALARM',
               4:'FAULT_REC', 5:'FAULT_LOCK'}

# ================================================================
# PLOT 1 — Ramp Up: Id Iq convergence
# ================================================================
def plot_ramp_up():
    d = df[df['scenario'] == 'ramp_up'].copy()
    if d.empty:
        print("No ramp_up data")
        return

    fig, axes = plt.subplots(3, 1, figsize=(12, 10))
    fig.suptitle('Scenario 1 — Normal Ramp Up (Iq_ref = 5A)', fontsize=14)

    # Id and Iq
    axes[0].plot(d['timestamp_ms'], d['Id'], label='Id (flux)', color='blue')
    axes[0].plot(d['timestamp_ms'], d['Iq'], label='Iq (torque)', color='red')
    axes[0].axhline(y=5.0, color='red', linestyle='--', alpha=0.5, label='Iq_ref=5A')
    axes[0].axhline(y=0.0, color='blue', linestyle='--', alpha=0.5, label='Id_ref=0A')
    axes[0].set_ylabel('Current (A)')
    axes[0].set_title('Id and Iq — should converge to 0 and 5A')
    axes[0].legend()
    axes[0].grid(True, alpha=0.3)

    # Vd and Vq
    axes[1].plot(d['timestamp_ms'], d['Vd'], label='Vd', color='green')
    axes[1].plot(d['timestamp_ms'], d['Vq'], label='Vq', color='orange')
    axes[1].set_ylabel('Voltage (V)')
    axes[1].set_title('Vd Vq — PI controller outputs')
    axes[1].legend()
    axes[1].grid(True, alpha=0.3)

    # Errors
    axes[2].plot(d['timestamp_ms'], d['Id_error'], label='Id error', color='blue', alpha=0.7)
    axes[2].plot(d['timestamp_ms'], d['Iq_error'], label='Iq error', color='red', alpha=0.7)
    axes[2].axhline(y=0, color='black', linestyle='--', alpha=0.3)
    axes[2].set_ylabel('Error (A)')
    axes[2].set_xlabel('Time (ms)')
    axes[2].set_title('Errors — should reduce toward zero')
    axes[2].legend()
    axes[2].grid(True, alpha=0.3)

    plt.tight_layout()
    plt.savefig('plot_ramp_up.png', dpi=150, bbox_inches='tight')
    print("Saved plot_ramp_up.png")
    plt.close()

# ================================================================
# PLOT 2 — Speed Reference Change
# ================================================================
def plot_speed_change():
    d = df[df['scenario'] == 'speed_change'].copy()
    if d.empty:
        print("No speed_change data")
        return

    fig, axes = plt.subplots(2, 1, figsize=(12, 8))
    fig.suptitle('Scenario 2 — Speed Reference Change (3A → 7A at 50ms)', fontsize=14)

    axes[0].plot(d['timestamp_ms'], d['Iq'], label='Iq actual', color='red')
    axes[0].plot(d['timestamp_ms'], d['Iq_ref'], label='Iq_ref', color='red',
                 linestyle='--', alpha=0.7)
    axes[0].plot(d['timestamp_ms'], d['Id'], label='Id actual', color='blue')
    axes[0].axvline(x=50.0, color='gray', linestyle=':', label='Reference change')
    axes[0].set_ylabel('Current (A)')
    axes[0].set_title('Iq tracking — should follow reference change')
    axes[0].legend()
    axes[0].grid(True, alpha=0.3)

    axes[1].plot(d['timestamp_ms'], d['Vq'], label='Vq', color='orange')
    axes[1].axvline(x=50.0, color='gray', linestyle=':', label='Reference change')
    axes[1].set_ylabel('Voltage (V)')
    axes[1].set_xlabel('Time (ms)')
    axes[1].set_title('Vq — PI output jumps at reference change')
    axes[1].legend()
    axes[1].grid(True, alpha=0.3)

    plt.tight_layout()
    plt.savefig('plot_speed_change.png', dpi=150, bbox_inches='tight')
    print("Saved plot_speed_change.png")
    plt.close()

# ================================================================
# PLOT 3 — STO Fault
# ================================================================
def plot_sto_fault():
    d = df[df['scenario'] == 'sto_fault'].copy()
    if d.empty:
        print("No sto_fault data")
        return

    fig, axes = plt.subplots(3, 1, figsize=(12, 10))
    fig.suptitle('Scenario 3 — STO Fault at 40ms', fontsize=14)

    axes[0].plot(d['timestamp_ms'], d['Iq'], label='Iq', color='red')
    axes[0].axvline(x=40.0, color='black', linestyle='--', label='STO triggered')
    axes[0].set_ylabel('Current (A)')
    axes[0].set_title('Iq — should freeze after STO')
    axes[0].legend()
    axes[0].grid(True, alpha=0.3)

    axes[1].plot(d['timestamp_ms'], d['CCR1'], label='CCR1', color='blue')
    axes[1].plot(d['timestamp_ms'], d['CCR2'], label='CCR2', color='green')
    axes[1].plot(d['timestamp_ms'], d['CCR3'], label='CCR3', color='red')
    axes[1].axvline(x=40.0, color='black', linestyle='--', label='STO triggered')
    axes[1].set_ylabel('CCR value')
    axes[1].set_title('CCR values — should freeze after STO')
    axes[1].legend()
    axes[1].grid(True, alpha=0.3)

    axes[2].plot(d['timestamp_ms'], d['state'], label='State', color='purple',
                 drawstyle='steps-post')
    axes[2].set_yticks([0,1,2,3,4,5])
    axes[2].set_yticklabels([STATE_NAMES[i] for i in range(6)])
    axes[2].axvline(x=40.0, color='black', linestyle='--', label='STO triggered')
    axes[2].set_ylabel('Drive state')
    axes[2].set_xlabel('Time (ms)')
    axes[2].set_title('State machine')
    axes[2].legend()
    axes[2].grid(True, alpha=0.3)

    plt.tight_layout()
    plt.savefig('plot_sto_fault.png', dpi=150, bbox_inches='tight')
    print("Saved plot_sto_fault.png")
    plt.close()

# ================================================================
# PLOT 4 — Stress Test
# ================================================================
def plot_stress():
    d = df[df['scenario'] == 'stress'].copy()
    if d.empty:
        print("No stress data")
        return

    fig, axes = plt.subplots(3, 1, figsize=(14, 10))
    fig.suptitle('Scenario 4 — Stress Test 10000 steps (1 second)', fontsize=14)

    axes[0].plot(d['timestamp_ms'], d['Iq'], label='Iq actual', color='red', linewidth=0.8)
    axes[0].plot(d['timestamp_ms'], d['Iq_ref'], label='Iq_ref', color='red',
                 linestyle='--', alpha=0.7, linewidth=1.5)
    axes[0].set_ylabel('Current (A)')
    axes[0].set_title('Iq tracking multiple reference changes')
    axes[0].legend()
    axes[0].grid(True, alpha=0.3)

    axes[1].plot(d['timestamp_ms'], d['Id'], label='Id (target=0)', color='blue', linewidth=0.8)
    axes[1].axhline(y=0, color='blue', linestyle='--', alpha=0.5)
    axes[1].set_ylabel('Current (A)')
    axes[1].set_title('Id — should stay near 0 throughout')
    axes[1].legend()
    axes[1].grid(True, alpha=0.3)

    axes[2].plot(d['timestamp_ms'], d['Vq'], label='Vq', color='orange', linewidth=0.8)
    axes[2].plot(d['timestamp_ms'], d['Vd'], label='Vd', color='green', linewidth=0.8)
    axes[2].set_ylabel('Voltage (V)')
    axes[2].set_xlabel('Time (ms)')
    axes[2].set_title('PI outputs — Vd Vq')
    axes[2].legend()
    axes[2].grid(True, alpha=0.3)

    plt.tight_layout()
    plt.savefig('plot_stress.png', dpi=150, bbox_inches='tight')
    print("Saved plot_stress.png")
    plt.close()

# ================================================================
# PLOT 5 — Clarke Park transforms verification
# ================================================================
def plot_transforms():
    d = df[df['scenario'] == 'ramp_up'].copy()
    if d.empty:
        return

    fig, axes = plt.subplots(2, 2, figsize=(14, 10))
    fig.suptitle('Transform Verification — Clarke and Park', fontsize=14)

    # Ia Ib vs theta
    axes[0,0].plot(d['theta'], d['Ia'], label='Ia', color='blue', linewidth=0.8)
    axes[0,0].plot(d['theta'], d['Ib'], label='Ib', color='red', linewidth=0.8)
    axes[0,0].set_xlabel('Theta (rad)')
    axes[0,0].set_ylabel('Current (A)')
    axes[0,0].set_title('ADC — Ia Ib sine waves vs theta')
    axes[0,0].legend()
    axes[0,0].grid(True, alpha=0.3)

    # Ialpha Ibeta vs theta
    axes[0,1].plot(d['theta'], d['Ialpha'], label='Ialpha', color='blue', linewidth=0.8)
    axes[0,1].plot(d['theta'], d['Ibeta'], label='Ibeta', color='red', linewidth=0.8)
    axes[0,1].set_xlabel('Theta (rad)')
    axes[0,1].set_ylabel('Current (A)')
    axes[0,1].set_title('After Clarke — Ialpha Ibeta still sine waves')
    axes[0,1].legend()
    axes[0,1].grid(True, alpha=0.3)

    # Id Iq vs time — should be DC
    axes[1,0].plot(d['timestamp_ms'], d['Id'], label='Id', color='blue', linewidth=0.8)
    axes[1,0].plot(d['timestamp_ms'], d['Iq'], label='Iq', color='red', linewidth=0.8)
    axes[1,0].set_xlabel('Time (ms)')
    axes[1,0].set_ylabel('Current (A)')
    axes[1,0].set_title('After Park — Id Iq become DC values')
    axes[1,0].legend()
    axes[1,0].grid(True, alpha=0.3)

    # Valpha Vbeta
    axes[1,1].plot(d['timestamp_ms'], d['Valpha'], label='Valpha', color='green', linewidth=0.8)
    axes[1,1].plot(d['timestamp_ms'], d['Vbeta'], label='Vbeta', color='orange', linewidth=0.8)
    axes[1,1].set_xlabel('Time (ms)')
    axes[1,1].set_ylabel('Voltage (V)')
    axes[1,1].set_title('After Inverse Park — Valpha Vbeta for SVPWM')
    axes[1,1].legend()
    axes[1,1].grid(True, alpha=0.3)

    plt.tight_layout()
    plt.savefig('plot_transforms.png', dpi=150, bbox_inches='tight')
    print("Saved plot_transforms.png")
    plt.close()

# ================================================================
# RUN ALL PLOTS
# ================================================================
print("\nGenerating plots...")
plot_ramp_up()
plot_speed_change()
plot_sto_fault()
plot_stress()
plot_transforms()

print("\nAll plots saved:")
print("  plot_ramp_up.png")
print("  plot_speed_change.png")
print("  plot_sto_fault.png")
print("  plot_stress.png")
print("  plot_transforms.png")