import paho.mqtt.client as mqtt
import time
import csv
import os
from datetime import datetime
from collections import deque

# ================= KONFIGURASI =================
BROKER = "broker.emqx.io"
PORT = 1883
TOPIC_RPM = "motor/rpm/filtered"
TOPIC_SETPOINT = "motor/setpoint"
TOPIC_KP = "motor/pid/kp"
TOPIC_KI = "motor/pid/ki"
TOPIC_KD = "motor/pid/kd"
TOPIC_KFF = "motor/pid/kff"
TOPIC_AI_SWITCH = "motor/ai/switch"

LOG_FILE = "pid_tuning_log_v16_critical_fix.csv"

# Variabel Global
current_rpm = 0.0
target_setpoint = 0.0 
ai_enabled = False

# ================= V16 CRITICAL FIX =================
# FOCUS: Eliminate Undershoot + Stable Low Setpoint + Gentle Downward

# 1. ASYMMETRIC FEEDFORWARD - HEAVILY REVISED
def calculate_feedforward(setpoint, rpm, error, direction, rpm_velocity):
    """Feedforward dengan extreme asymmetry + velocity consideration"""
    
    # Base FF scaling dengan setpoint (lebih conservative)
    if setpoint < 2000:
        base_ff = 0.012  # Very low for low setpoint
    elif setpoint < 3500:
        base_ff = 0.015 + (setpoint - 2000) / 10000.0 * 0.008  # 0.015-0.023
    else:
        base_ff = 0.023 + (setpoint - 3500) / 10000.0 * 0.012  # 0.023-0.035
    
    if direction == "UP":
        # Upward: progressive boost based on error
        if error > 1500:
            boost = min(error / 5000.0, 0.35) * 0.016
            return base_ff + boost
        elif error > 500:
            boost = (error - 500) / 5000.0 * 0.010
            return base_ff + boost
        return base_ff
    
    elif direction == "DOWN":
        # Downward: EXTREME cut to prevent undershoot
        distance = abs(rpm - setpoint)
        
        # Phase 1: Far from target (distance > 2500)
        if distance > 2500:
            return base_ff * 0.15  # 85% cut (very gentle start)
        
        # Phase 2: Approaching (1000 < distance < 2500)
        elif distance > 1000:
            # Gradual reduction dari 0.15 ke 0.05
            ratio = (distance - 1000) / 1500.0
            ff_multiplier = 0.05 + ratio * 0.10
            return base_ff * ff_multiplier
        
        # Phase 3: Near target (500 < distance < 1000)
        elif distance > 500:
            return base_ff * 0.03  # 97% cut (precision braking)
        
        # Phase 4: Very close (distance < 500)
        else:
            # Consider velocity untuk prevent undershoot
            if rpm_velocity < -50:  # RPM falling fast
                return 0.0  # Zero FF, let PID handle
            return base_ff * 0.02  # 98% cut
    
    return base_ff * 0.5  # Default STABLE

# 2. DIRECTIONAL PID - REFINED WITH LOW-SETPOINT PRIORITY
# UPWARD MOVEMENT (Fine-tuned untuk reduce overshoot)
KP_UP_FAR = 0.35      # Turun dari 0.38 (gentler acceleration)
KI_UP_FAR = 0.0
KD_UP_FAR = 0.18      # Naik dari 0.15 (more damping)

KP_UP_MID = 0.25      # Turun dari 0.28
KI_UP_MID = 0.08      # Turun dari 0.10
KD_UP_MID = 0.25      # Naik dari 0.22

KP_UP_CLOSE = 0.16    # Turun dari 0.18 (prevent overshoot)
KI_UP_CLOSE = 0.22    # Turun dari 0.25
KD_UP_CLOSE = 0.32    # Naik dari 0.28 (strong damping)

# DOWNWARD MOVEMENT - EXTREME GENTLE (prevent undershoot)
KP_DOWN_FAR = 0.12    # Turun dari 0.18 (very gentle)
KI_DOWN_FAR = 0.0
KD_DOWN_FAR = 0.35    # Naik dari 0.28 (strong damping)

KP_DOWN_MID = 0.10    # Turun dari 0.16 (critical untuk stability)
KI_DOWN_MID = 0.02    # Turun dari 0.05 (minimal integral)
KD_DOWN_MID = 0.40    # Naik dari 0.32 (very strong damping)

KP_DOWN_CLOSE = 0.08  # Turun dari 0.14 (extreme gentleness)
KI_DOWN_CLOSE = 0.12  # Turun dari 0.18
KD_DOWN_CLOSE = 0.45  # Naik dari 0.35 (maximum damping)

# LOW SETPOINT (<2000) - PRIORITY FIX
KP_LOW_FAR = 0.30     # Untuk error besar di low setpoint
KI_LOW_FAR = 0.0
KD_LOW_FAR = 0.20

KP_LOW_MID = 0.22
KI_LOW_MID = 0.12
KD_LOW_MID = 0.28

KP_LOW_CLOSE = 0.18   # Naik dari 0.22 (more responsive)
KI_LOW_CLOSE = 0.28   # Naik dari 0.18 (stronger correction)
KD_LOW_CLOSE = 0.32   # Naik dari 0.25 (prevent oscillation)

# THRESHOLDS
ERROR_THRESHOLD_CLOSE = 600   # Turun dari 800 (earlier transition)
ERROR_THRESHOLD_FAR = 2200    # Turun dari 2500

# LOW SETPOINT THRESHOLDS
LOW_SETPOINT_THRESHOLD = 2500  # Naik dari 2000
LOW_ERROR_FAR = 800
LOW_ERROR_CLOSE = 300

# Emergency & Anti-Undershoot
EMERGENCY_ERROR_THRESHOLD = 250  # Turun dari 350 (earlier intervention)
EMERGENCY_KI_BOOST = 0.40        # Naik dari 0.35
UNDERSHOOT_THRESHOLD = -150      # Naik dari -200 (earlier detection)
UNDERSHOOT_KP_BOOST = 2.0        # Naik dari 1.5 (stronger recovery)

# PID saat ini
current_kp = 0.5
current_ki = 0.1
current_kd = 0.05
current_kff = 0.0
current_state = "IDLE"
current_direction = "NONE"

# INTEGRAL MANAGEMENT
integral_accumulator = 0.0
INTEGRAL_MAX = 1200              # Turun dari 1500 (tighter control)
INTEGRAL_STEP_MULTIPLIER = 0.30  # Turun dari 0.35
INTEGRAL_DECAY_RATE = 0.992      # Turun dari 0.995 (faster decay)

# State tracking
steady_state_counter = 0
large_error_duration = 0
undershoot_detected = False
undershoot_duration = 0

# ERROR & RPM HISTORY
error_history = deque(maxlen=12)  # Naik dari 10
rpm_history = deque(maxlen=6)     # Naik dari 4
rpm_velocity = 0.0
last_rpm = 0.0
last_error = 0.0
last_setpoint = 0.0

# TRANSITION
transition_active = False
transition_start_time = 0
transition_type = "NONE"
transition_phase = "INITIAL"  # INITIAL, MIDWAY, FINAL

# ================= FUNGSI UTILITAS =================
def smooth_filter(value, history):
    """Simple moving average"""
    history.append(value)
    return sum(history) / len(history)

def calculate_error_rate():
    """Hitung rate of change dari error"""
    if len(error_history) < 4:
        return 0.0
    recent = list(error_history)[-4:]
    return (recent[-1] - recent[0]) / 4.0

def calculate_rpm_velocity(current_rpm, last_rpm):
    """Hitung velocity RPM (RPM/s)"""
    return (current_rpm - last_rpm) * 5  # Sampling ~200ms = 5Hz

def detect_direction(rpm, setpoint):
    """Deteksi arah pergerakan"""
    diff = setpoint - rpm
    if diff > 100:
        return "UP"
    elif diff < -100:
        return "DOWN"
    else:
        return "STABLE"

def detect_transition_phase(error_abs, setpoint, rpm, transition_type):
    """Deteksi fase transisi"""
    distance_pct = (error_abs / setpoint) * 100 if setpoint > 0 else 100
    
    if distance_pct > 40:
        return "INITIAL"
    elif distance_pct > 15:
        return "MIDWAY"
    else:
        return "FINAL"

def interpolate_params(error, direction, setpoint, rpm):
    """Smooth interpolation dengan LOW SETPOINT PRIORITY"""
    
    # PRIORITY: Low setpoint handling
    if setpoint < LOW_SETPOINT_THRESHOLD:
        error_abs = abs(error)
        if error_abs > LOW_ERROR_FAR:
            return KP_LOW_FAR, KI_LOW_FAR, KD_LOW_FAR, "LOW_FAR"
        elif error_abs > LOW_ERROR_CLOSE:
            ratio = (error_abs - LOW_ERROR_CLOSE) / (LOW_ERROR_FAR - LOW_ERROR_CLOSE)
            ratio = max(0.0, min(1.0, ratio))
            kp = KP_LOW_CLOSE + ratio * (KP_LOW_MID - KP_LOW_CLOSE)
            ki = KI_LOW_CLOSE + ratio * (KI_LOW_MID - KI_LOW_CLOSE)
            kd = KD_LOW_CLOSE + ratio * (KD_LOW_MID - KD_LOW_CLOSE)
            return kp, ki, kd, "LOW_MID"
        else:
            return KP_LOW_CLOSE, KI_LOW_CLOSE, KD_LOW_CLOSE, "LOW_CLOSE"
    
    # Normal setpoint handling
    error_abs = abs(error)
    
    if direction == "UP":
        if error_abs > ERROR_THRESHOLD_FAR:
            return KP_UP_FAR, KI_UP_FAR, KD_UP_FAR, "UP_FAR"
        elif error_abs > ERROR_THRESHOLD_CLOSE:
            ratio = (error_abs - ERROR_THRESHOLD_CLOSE) / (ERROR_THRESHOLD_FAR - ERROR_THRESHOLD_CLOSE)
            ratio = max(0.0, min(1.0, ratio))
            kp = KP_UP_CLOSE + ratio * (KP_UP_MID - KP_UP_CLOSE)
            ki = KI_UP_CLOSE + ratio * (KI_UP_MID - KI_UP_CLOSE)
            kd = KD_UP_CLOSE + ratio * (KD_UP_MID - KD_UP_CLOSE)
            return kp, ki, kd, "UP_MID"
        else:
            return KP_UP_CLOSE, KI_UP_CLOSE, KD_UP_CLOSE, "UP_CLOSE"
    
    elif direction == "DOWN":
        if error_abs > ERROR_THRESHOLD_FAR:
            return KP_DOWN_FAR, KI_DOWN_FAR, KD_DOWN_FAR, "DOWN_FAR"
        elif error_abs > ERROR_THRESHOLD_CLOSE:
            ratio = (error_abs - ERROR_THRESHOLD_CLOSE) / (ERROR_THRESHOLD_FAR - ERROR_THRESHOLD_CLOSE)
            ratio = max(0.0, min(1.0, ratio))
            kp = KP_DOWN_CLOSE + ratio * (KP_DOWN_MID - KP_DOWN_CLOSE)
            ki = KI_DOWN_CLOSE + ratio * (KI_DOWN_MID - KI_DOWN_CLOSE)
            kd = KD_DOWN_CLOSE + ratio * (KD_DOWN_MID - KD_DOWN_CLOSE)
            return kp, ki, kd, "DOWN_MID"
        else:
            return KP_DOWN_CLOSE, KI_DOWN_CLOSE, KD_DOWN_CLOSE, "DOWN_CLOSE"
    
    else:  # STABLE
        return 0.12, 0.25, 0.35, "STABLE"

# ================= LOGGING =================
def init_csv():
    if not os.path.exists(LOG_FILE):
        with open(LOG_FILE, mode='w', newline='') as file:
            writer = csv.writer(file)
            writer.writerow(["Timestamp", "Time_Sec", "Setpoint", "RPM", 
                           "Error", "Error_Rate", "RPM_Velocity", "Direction", 
                           "Kp", "Ki", "Kd", "Kff", "State", "Integral", 
                           "Emergency", "Undershoot", "Phase"])

def log_data(error, error_rate, rpm, emergency_mode, undershoot_flag, phase):
    try:
        with open(LOG_FILE, mode='a', newline='') as file:
            writer = csv.writer(file)
            time_str = datetime.now().strftime("%H:%M:%S.%f")[:-3]
            writer.writerow([
                time_str, time.time(), target_setpoint, rpm,
                error, error_rate, rpm_velocity, current_direction, 
                current_kp, current_ki, current_kd, current_kff, 
                current_state, integral_accumulator, emergency_mode, 
                undershoot_flag, phase
            ])
    except Exception:
        pass

# ================= MQTT CALLBACKS =================
def on_connect(client, userdata, flags, rc, properties=None):
    if rc == 0:
        print("=" * 80)
        print("✅ CONNECTED TO MQTT BROKER")
        print(f"📊 Logging to: {LOG_FILE}")
        print("=" * 80)
        client.subscribe(TOPIC_RPM)
        client.subscribe(TOPIC_SETPOINT)
        client.subscribe(TOPIC_AI_SWITCH)

def on_message(client, userdata, msg):
    global current_rpm, target_setpoint, ai_enabled, last_rpm
    global integral_accumulator, last_error, last_setpoint
    global steady_state_counter, large_error_duration
    global transition_active, transition_start_time, transition_type, transition_phase
    global undershoot_detected, undershoot_duration, rpm_velocity
    
    try:
        topic = msg.topic
        payload = msg.payload.decode()
        
        if topic == TOPIC_RPM:
            current_rpm = float(payload)
            rpm_filtered = smooth_filter(current_rpm, rpm_history)
            rpm_velocity = calculate_rpm_velocity(rpm_filtered, last_rpm)
            last_rpm = rpm_filtered
            
            if ai_enabled:
                run_advanced_ai(client, rpm_filtered)
            else:
                log_data(target_setpoint - rpm_filtered, 0, rpm_filtered, 
                        False, False, "MANUAL")
                
        elif topic == TOPIC_SETPOINT:
            new_setpoint = float(payload)
            
            # Detect transition type
            if abs(new_setpoint - last_setpoint) > 500:
                transition_active = True
                transition_start_time = time.time()
                transition_type = "UP" if new_setpoint > last_setpoint else "DOWN"
                transition_phase = "INITIAL"
                print(f"\n{'='*80}")
                print(f"🔄 {transition_type} TRANSITION: {last_setpoint} → {new_setpoint}")
                print(f"{'='*80}")
            
            target_setpoint = new_setpoint
            last_setpoint = new_setpoint
            
            # Reset state
            integral_accumulator = 0.0
            error_history.clear()
            rpm_history.clear()
            last_error = 0.0
            last_rpm = 0.0
            rpm_velocity = 0.0
            steady_state_counter = 0
            large_error_duration = 0
            undershoot_detected = False
            undershoot_duration = 0
            
        elif topic == TOPIC_AI_SWITCH:
            ai_enabled = (payload == "ON")
            if ai_enabled:
                print("\n" + "="*80)
                print("🤖 AI MODE: V16 CRITICAL FIX ACTIVATED")
                print("="*80)
                print(f"🔧 Critical Fixes:")
                print(f"   • Extreme Asymmetric FF (2-15% for DOWN vs UP)")
                print(f"   • Velocity-aware FF (prevent undershoot)")
                print(f"   • Ultra-gentle downward PID (Kp: 0.08-0.12)")
                print(f"   • Low-setpoint priority (<2500 RPM special tuning)")
                print(f"   • Enhanced undershoot detection (2.0x recovery boost)")
                print(f"   • Transition phase detection (INITIAL/MIDWAY/FINAL)")
                print("="*80 + "\n")
            else:
                print("⏸️  AI MODE: DEACTIVATED\n")
            integral_accumulator = 0.0
            
    except ValueError:
        pass

def run_advanced_ai(client, rpm_filtered):
    global current_kp, current_ki, current_kd, current_kff, current_state
    global integral_accumulator, last_error, current_direction
    global steady_state_counter, large_error_duration
    global transition_active, transition_start_time, transition_type, transition_phase
    global undershoot_detected, undershoot_duration
    
    real_error = target_setpoint - rpm_filtered
    error_abs = abs(real_error)
    
    # Track error history
    error_history.append(real_error)
    error_rate = calculate_error_rate()
    
    # Detect direction
    current_direction = detect_direction(rpm_filtered, target_setpoint)
    
    # Update transition phase
    if transition_active:
        transition_phase = detect_transition_phase(error_abs, target_setpoint, 
                                                   rpm_filtered, transition_type)
        
        # Check transition completion
        if time.time() - transition_start_time > 40:
            transition_active = False
            print(f"⏱️  {transition_type} TRANSITION TIMEOUT")
        elif error_abs < 100 and abs(error_rate) < 12 and abs(rpm_velocity) < 30:
            transition_active = False
            print(f"✓ {transition_type} TRANSITION COMPLETE (Phase: {transition_phase})")
    
    # ANTI-UNDERSHOOT DETECTION (enhanced)
    if real_error < UNDERSHOOT_THRESHOLD:
        undershoot_detected = True
        undershoot_duration += 1
        if undershoot_duration == 1:
            print(f"⚠️  UNDERSHOOT DETECTED: Error {int(real_error)}, Velocity {int(rpm_velocity)}")
    else:
        if undershoot_detected and undershoot_duration > 0:
            print(f"✓ UNDERSHOOT RECOVERED (Duration: {undershoot_duration})")
        undershoot_detected = False
        undershoot_duration = 0
    
    # 1. DIRECTIONAL PID TUNING (with LOW SETPOINT PRIORITY)
    current_kp, current_ki, current_kd, current_state = interpolate_params(
        real_error, current_direction, target_setpoint, rpm_filtered
    )
    
    # 2. ANTI-UNDERSHOOT CORRECTION (stronger)
    if undershoot_detected and undershoot_duration > 2:
        current_kp *= UNDERSHOOT_KP_BOOST  # 2.0x boost
        current_ki *= 1.5
        current_kd *= 0.6
        current_state += "_UNDERSHOOT"
    
    # 3. EMERGENCY MODE untuk persistent error
    emergency_mode = False
    if error_abs > EMERGENCY_ERROR_THRESHOLD and current_state.endswith("CLOSE"):
        large_error_duration += 1
        if large_error_duration > 20:  # Turun dari 25
            emergency_mode = True
            current_ki = EMERGENCY_KI_BOOST
            current_state += "_EMERGENCY"
    else:
        large_error_duration = 0
    
    # 4. ASYMMETRIC FEEDFORWARD (with velocity)
    current_kff = calculate_feedforward(target_setpoint, rpm_filtered, 
                                       error_abs, current_direction, rpm_velocity)
    
    # 5. INTEGRAL ACCUMULATION (tighter control)
    if current_ki > 0:
        integral_step = real_error * INTEGRAL_STEP_MULTIPLIER
        integral_step = max(-120, min(120, integral_step))  # Turun dari 150
        integral_accumulator = integral_accumulator * INTEGRAL_DECAY_RATE + integral_step
        integral_accumulator = max(-INTEGRAL_MAX, min(INTEGRAL_MAX, integral_accumulator))
        
        # Aggressive reset di deadzone
        if error_abs < 40 and abs(error_rate) < 8:
            integral_accumulator *= 0.90  # Faster decay dari 0.95
    else:
        integral_accumulator *= 0.96  # Turun dari 0.98
    
    # 6. DOWNWARD TRANSITION - Phase-specific adjustments
    if transition_active and transition_type == "DOWN":
        if transition_phase == "INITIAL":
            # Very gentle initial deceleration
            current_kp *= 0.70
            current_kd *= 1.3
            current_kff *= 0.40
        elif transition_phase == "MIDWAY":
            # Moderate braking
            current_kp *= 0.80
            current_kd *= 1.2
            current_kff *= 0.50
        else:  # FINAL
            # Precision landing
            current_kp *= 0.85
            current_kd *= 1.15
            current_kff *= 0.60
        
        # Extra safety jika velocity terlalu tinggi
        if rpm_velocity < -200:  # Falling too fast
            current_kff *= 0.5
            current_kd *= 1.3
    
    # 7. SAFETY BOUNDS
    current_kp = max(0.08, min(0.60, current_kp))
    current_ki = max(0.0, min(0.45, current_ki))
    current_kd = max(0.15, min(0.55, current_kd))
    current_kff = max(0.0, min(0.045, current_kff))
    
    # 8. PUBLISH PARAMETERS
    client.publish(TOPIC_KP, f"{current_kp:.4f}")
    client.publish(TOPIC_KI, f"{current_ki:.4f}")
    client.publish(TOPIC_KD, f"{current_kd:.4f}")
    client.publish(TOPIC_KFF, f"{current_kff:.4f}")
    
    # 9. LOGGING
    log_data(real_error, error_rate, rpm_filtered, emergency_mode, 
            undershoot_detected, transition_phase)
    
    # 10. STATUS PRINT (enhanced)
    current_time = int(time.time() * 2)
    if current_time % 2 == 0:
        icons = ""
        if emergency_mode:
            icons += "🚨"
        if transition_active:
            icons += f"🔄{transition_type}[{transition_phase}]"
        if undershoot_detected:
            icons += "⚠️"
        if target_setpoint < LOW_SETPOINT_THRESHOLD:
            icons += "🔽"
        
        vel_indicator = "▼" if rpm_velocity < -50 else "▲" if rpm_velocity > 50 else "─"
        
        status_line = (
            f"{icons:20s} [{current_state:12s}] "
            f"SP:{int(target_setpoint):4d} | "
            f"RPM:{int(rpm_filtered):4d} {vel_indicator} | "
            f"Err:{int(real_error):5d} | "
            f"I:{int(integral_accumulator):4d} | "
            f"FF:{current_kff:.3f}"
        )
        print(status_line)
    
    last_error = real_error

# ================= MAIN =================
print("\n" + "="*80)
print("🚀 ESP32 PID MOTOR CONTROL - V16 CRITICAL FIX")
print("="*80)
print("🎯 Critical Improvements:")
print("   ✓ Extreme asymmetric FF (2-15% DOWN vs 100-135% UP)")
print("   ✓ Velocity-aware feedforward (prevent overshoot/undershoot)")
print("   ✓ Ultra-gentle downward PID (Kp: 0.08-0.12, heavy damping)")
print("   ✓ Low-setpoint PRIORITY (<2500 RPM special handling)")
print("   ✓ Enhanced undershoot detection + 2.0x recovery boost")
print("   ✓ Transition phase detection (INITIAL/MIDWAY/FINAL)")
print("   ✓ Tighter integral control (max 1200, faster decay)")
print("="*80)
print("📋 Test Scenarios:")
print("   1. Upward: 2000→4500 RPM (expect <10% overshoot)")
print("   2. Downward: 4500→1500 RPM (expect ZERO undershoot)")
print("   3. Low setpoint: 1500 RPM (expect <100 avg error)")
print("="*80 + "\n")

init_csv()

client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION1, f"Python_AI_V16_{int(time.time())}")
client.on_connect = on_connect
client.on_message = on_message

print("🔌 Connecting to MQTT Broker...")
try:
    client.connect(BROKER, PORT, 60)
    client.loop_forever()
except KeyboardInterrupt:
    print("\n\n" + "="*80)
    print("🛑 STOPPED BY USER")
    print("="*80)
except Exception as e:
    print(f"\n❌ ERROR: {e}")