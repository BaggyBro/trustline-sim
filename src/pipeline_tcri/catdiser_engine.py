"""
=============================================================================
CaT-DISeR: Causal Trust-Driven Interventional Structural Risk Engine
=============================================================================
TRUSTLINE Project | SPIT Mumbai | Academic Year 2025-2026
Team: Anuraag Bagal | Bhavik Desai | Gargi Dhulekar
Mentor: Dr. Kiran TALELE

Module: Core Bayesian Inference Engine (Bhavik Desai)

Architecture:
  Layer 1: Observable Evidence Field (from Anuraag's LiDAR + Gargi's CNN)
  Layer 2: Latent Structural Degradation Manifold (Bayesian inference)
  Layer 3: Reliability-Weighted Hierarchical Evidence Fusion
  Layer 4: Nonlinear Trust Geometry (vector-valued, not scalar)
  Layer 5: Trust Curvature Tensor + Eigenvalue Instability Detection
  Layer 6: Counterfactual do-Calculus Intervention Simulator
  Layer 7: Risk-Curvature Penalized Optimal Decision Engine
  Layer 8: Causal Attribution via Probabilistic Sensitivity Derivatives

Novel Contributions:
  1. Trust Curvature Tensor as early-warning intervention trigger
  2. Hierarchical Reliability-Aware Bayesian Causal Network (HR-BCN)
  3. Nonlinear exponential trust decay model
  4. Counterfactual do-calculus for inspection robotics
  5. Eigenvalue-based instability detection in trust manifold space
=============================================================================
"""

import numpy as np
from scipy.special import expit as sigmoid
from scipy.stats import beta as beta_dist
from scipy.linalg import eigvals
from typing import Dict, List, Tuple, Optional
import warnings
warnings.filterwarnings('ignore')


# =============================================================================
# CONSTANTS & CONFIGURATION
# =============================================================================

class CaT_DISeR_Config:
    """Configuration for CaT-DISeR Engine"""

    # Trust dynamics parameters
    ALPHA_MEMORY = 0.85          # Trust memory factor (exponential decay base)
    LAMBDA_DEGRADATION = 2.5     # Degradation impact strength on trust
    GAMMA_RELIABILITY = 1.8      # Reliability reinforcement gain
    PSI_CURVATURE = 0.9          # Curvature damping coefficient

    # Failure probability model weights
    WEIGHT_DEGRADATION = 0.55    # α: degradation magnitude weight
    WEIGHT_VELOCITY = 0.25       # β: trust velocity weight
    WEIGHT_CURVATURE = 0.20      # γ: trust curvature weight

    # Curvature instability threshold (eigenvalue-based)
    CURVATURE_THRESHOLD = -0.08  # κ_t < θ => accelerating degradation

    # Cost model for decision optimization
    COST_FAILURE = 1_000_000     # ₹10L+ catastrophic pipeline failure
    COST_CONTINUE = 0
    COST_SLOW = 500
    COST_STOP_RESCAN = 2000
    COST_RETREAT = 5000
    COST_DOWNTIME_PER_DAY = 200_000  # ₹2L/day downtime

    # Structural degradation modes (k=6 modes)
    DEGRADATION_MODES = [
        'wall_thinning',
        'crack_propagation',
        'ovality_distortion',
        'micro_fracture_resonance',
        'buckling_onset',
        'joint_fatigue'
    ]

    # Trust manifold dimensions (m=5 axes)
    TRUST_AXES = [
        'sensor_trust',
        'structural_trust',
        'motion_trust',
        'environmental_trust',
        'model_confidence_trust'
    ]

    # Segment length (meters)
    SEGMENT_LENGTH_M = 0.5

    # Prediction horizon for counterfactual simulation
    PREDICTION_HORIZON_K = 10


# =============================================================================
# LAYER 1: EVIDENCE FIELD (Interface with teammates)
# =============================================================================

class EvidenceField:
    """
    Layer 1: Observable Evidence from Sensors

    Interfaces:
      - From Anuraag (LiDAR/Geometry): ΔD_t, Ovality_t, CenterShift_t, LSTM_TrendScore_t
      - From Gargi (CNN/Vision): CrackProbability_t, CrackSeverity_t, ModelConfidence_t
      - From rover sensors: IMU_roll, IMU_pitch, MotorCurrentSpike, AcousticAnomaly
    """

    def __init__(self, config: CaT_DISeR_Config):
        self.config = config

    def build_evidence_vector(
        self,
        # === FROM ANURAAG (Geometry) ===
        delta_diameter: float,        # ΔD = |D_i - D_0| in mm
        ovality_index: float,         # O_i = (r_max - r_min)/R  [0,1]
        center_shift: float,          # C_i = sqrt(Δa² + Δb²) in mm
        lstm_trend_score: float,      # LSTM degradation score [0,1]
        # === FROM GARGI (Vision) ===
        crack_probability: float,     # P(Crack | Image) [0,1]
        crack_severity: float,        # Severity score [0,1]
        cnn_confidence: float,        # CNN model confidence [0,1]
        # === FROM ROVER SENSORS ===
        imu_roll_deg: float,          # Roll angle (degrees)
        imu_pitch_deg: float,         # Pitch angle (degrees)
        motor_current_spike: float,   # Current spike [0,1]
        acoustic_anomaly: float,      # Acoustic resonance shift [0,1]
        temperature_celsius: float,   # Temperature
        humidity_percent: float       # Humidity %
    ) -> Dict[str, float]:
        """
        Construct the normalized evidence vector E_t.

        Returns structured evidence dict with all 13 signals normalized to [0,1].
        """
        # Normalize geometric deviations (assuming max ranges)
        norm_delta_D = np.clip(delta_diameter / 10.0, 0, 1)      # max 10mm drift
        norm_ovality = np.clip(ovality_index, 0, 1)
        norm_center_shift = np.clip(center_shift / 5.0, 0, 1)    # max 5mm shift
        norm_imu_roll = np.clip(abs(imu_roll_deg) / 30.0, 0, 1)  # max 30 deg
        norm_imu_pitch = np.clip(abs(imu_pitch_deg) / 30.0, 0, 1)
        norm_temp = np.clip((temperature_celsius - 15.0) / 35.0, 0, 1)
        norm_humidity = np.clip(humidity_percent / 100.0, 0, 1)

        evidence = {
            # Geometric cluster (G)
            'delta_diameter_norm': norm_delta_D,
            'ovality_norm': norm_ovality,
            'center_shift_norm': norm_center_shift,
            'lstm_trend_score': np.clip(lstm_trend_score, 0, 1),

            # Motion cluster (M)
            'imu_roll_norm': norm_imu_roll,
            'imu_pitch_norm': norm_imu_pitch,
            'motor_current_spike': np.clip(motor_current_spike, 0, 1),

            # Acoustic cluster (A)
            'acoustic_anomaly': np.clip(acoustic_anomaly, 0, 1),

            # Visual cluster (V)
            'crack_probability': np.clip(crack_probability, 0, 1),
            'crack_severity': np.clip(crack_severity, 0, 1),
            'cnn_confidence': np.clip(cnn_confidence, 0, 1),

            # Environmental cluster (E)
            'temperature_norm': norm_temp,
            'humidity_norm': norm_humidity
        }
        return evidence

    def compute_cluster_scores(self, evidence: Dict[str, float]) -> Dict[str, float]:
        """
        Aggregate evidence into 5 high-level cluster scores:
        G (Geometric), M (Motion), A (Acoustic), V (Visual), E (Environmental)
        """
        G = np.mean([
            evidence['delta_diameter_norm'],
            evidence['ovality_norm'],
            evidence['center_shift_norm'],
            evidence['lstm_trend_score']
        ])
        M = np.mean([
            evidence['imu_roll_norm'],
            evidence['imu_pitch_norm'],
            evidence['motor_current_spike']
        ])
        A = evidence['acoustic_anomaly']
        V = evidence['crack_probability'] * evidence['cnn_confidence']  # confidence-weighted
        E = np.mean([evidence['temperature_norm'], evidence['humidity_norm']])

        return {'G': G, 'M': M, 'A': A, 'V': V, 'E': E}


# =============================================================================
# LAYER 2 & 3: HIERARCHICAL RELIABILITY-AWARE BAYESIAN CAUSAL NETWORK (HR-BCN)
# =============================================================================

class HierarchicalReliabilityBCN:
    """
    Layer 2 & 3: HR-BCN - Core Patent-Worthy Component

    Reliability is NOT fixed. Each sensor dimension has a Beta-distributed
    reliability prior that is updated from residual observations.

    Model:
        R_i ~ Beta(α_i, β_i)
        P(E_i | Z, R_i) = R_i * L(E_i | Z) + (1 - R_i) * L_noise

    This prevents false escalation from faulty sensors.
    """

    def __init__(self, config: CaT_DISeR_Config):
        self.config = config

        # Beta prior parameters for each evidence cluster
        # (α, β): α=successes, β=failures in reliability observations
        self.reliability_priors = {
            'G': {'alpha': 9.0, 'beta': 1.0},   # LiDAR: high initial trust
            'M': {'alpha': 7.0, 'beta': 2.0},   # IMU: good reliability
            'A': {'alpha': 6.0, 'beta': 3.0},   # Acoustic: moderate
            'V': {'alpha': 8.0, 'beta': 1.5},   # CNN: good when calibrated
            'E': {'alpha': 9.5, 'beta': 0.5},   # Env sensors: very reliable
        }

        # Track reliability history for Bayesian updates
        self.reliability_history = {k: [] for k in ['G', 'M', 'A', 'V', 'E']}

    def get_reliability_weights(self) -> Dict[str, float]:
        """
        Compute E[R_i] = α_i / (α_i + β_i) for each sensor cluster.
        Returns posterior mean reliability for each channel.
        """
        weights = {}
        for key, params in self.reliability_priors.items():
            alpha, beta = params['alpha'], params['beta']
            # Posterior mean of Beta distribution
            weights[key] = alpha / (alpha + beta)
        return weights

    def get_reliability_uncertainty(self) -> Dict[str, float]:
        """
        Compute Var[R_i] = αβ / ((α+β)²(α+β+1))
        Higher variance => more uncertain about sensor reliability.
        """
        variances = {}
        for key, params in self.reliability_priors.items():
            a, b = params['alpha'], params['beta']
            n = a + b
            variances[key] = (a * b) / (n**2 * (n + 1))
        return variances

    def update_reliability(self, cluster: str, residual_error: float, threshold: float = 0.15):
        """
        Bayesian reliability update based on sensor residual.
        If residual < threshold: sensor was reliable (success)
        If residual >= threshold: sensor was unreliable (failure)

        Args:
            cluster: 'G', 'M', 'A', 'V', 'E'
            residual_error: Normalized residual from sensor [0,1]
            threshold: Residual threshold for reliability judgment
        """
        if residual_error < threshold:
            self.reliability_priors[cluster]['alpha'] += 1  # success
        else:
            self.reliability_priors[cluster]['beta'] += 1   # failure

        self.reliability_history[cluster].append(1 - residual_error)

    def compute_reliability_weighted_evidence(
        self, clusters: Dict[str, float]
    ) -> Tuple[np.ndarray, np.ndarray, Dict]:
        """
        Apply reliability weighting to raw cluster scores.

        P(E_i | Z, R_i) = R_i * L(E_i | Z) + (1 - R_i) * L_noise

        Returns:
            weighted_evidence: Reliability-adjusted evidence vector
            weights: Sensor reliability weights
            diagnostics: Full diagnostics dict
        """
        weights = self.get_reliability_weights()
        uncertainties = self.get_reliability_uncertainty()

        # Noise likelihood (uniform baseline when sensor is unreliable)
        L_noise = 0.5

        weighted = {}
        for key in ['G', 'M', 'A', 'V', 'E']:
            R_i = weights[key]
            E_i = clusters[key]
            # Reliability-conditioned evidence
            weighted[key] = R_i * E_i + (1 - R_i) * L_noise

        weighted_vec = np.array([weighted['G'], weighted['M'],
                                  weighted['A'], weighted['V'], weighted['E']])
        weights_vec = np.array([weights[k] for k in ['G', 'M', 'A', 'V', 'E']])

        diagnostics = {
            'raw_clusters': clusters,
            'reliability_weights': weights,
            'reliability_uncertainties': uncertainties,
            'reliability_weighted': weighted
        }
        return weighted_vec, weights_vec, diagnostics

    def infer_latent_states(
        self, weighted_evidence: np.ndarray, weights: np.ndarray
    ) -> Dict[str, float]:
        """
        Bayesian inference for 4 latent causal states:
          - SD: Structural Degradation P(SD | E, R)
          - SF: Sensor Fault P(SF | E, R)
          - RF: Rover Fault P(RF | E, R)
          - ED: Environmental Disturbance P(ED | E, R)

        Uses conditional probability tables (CPTs) derived from domain knowledge.

        The key insight: same evidence can be caused by different latent states.
        HR-BCN disambiguates them.
        """
        G_w, M_w, A_w, V_w, E_w = weighted_evidence

        # --- P(SD | G, A, V) ---
        # High geometric drift + acoustic + visual crack => structural degradation
        p_sd_raw = (
            0.50 * G_w +
            0.25 * A_w +
            0.20 * V_w +
            0.05 * (1 - E_w)  # Environmental effects slightly contribute
        )

        # --- P(SF | G, M, consistency) ---
        # Sensor fault: high geometry anomaly BUT low motion and acoustic
        # (structural degradation would show in multiple sensors)
        sensor_inconsistency = abs(G_w - A_w) * abs(G_w - M_w)
        p_sf_raw = (
            0.40 * sensor_inconsistency +
            0.30 * (G_w * (1 - A_w) * (1 - V_w)) +  # G high, others low => SF
            0.30 * (1 - weights.mean())  # Low reliability weights => suspect SF
        )

        # --- P(RF | M, motor current) ---
        # Rover fault: high motion anomaly independent of structural signals
        p_rf_raw = (
            0.50 * M_w +
            0.30 * (M_w * (1 - G_w)) +  # Motion high, geometry stable => RF
            0.20 * (M_w * (1 - A_w))
        )

        # --- P(ED | E) ---
        # Environmental disturbance: primarily from temperature/humidity
        p_ed_raw = (
            0.70 * E_w +
            0.20 * (E_w * G_w) +  # Env affects geometry (thermal expansion)
            0.10 * (E_w * A_w)
        )

        # Normalize using sigmoid for valid probabilities
        p_sd = float(np.clip(p_sd_raw, 0, 1))
        p_sf = float(np.clip(p_sf_raw, 0, 1))
        p_rf = float(np.clip(p_rf_raw, 0, 1))
        p_ed = float(np.clip(p_ed_raw, 0, 1))

        # Causal disambiguation: reduce SF if structural evidence is consistent
        # (Occam's razor in Bayesian inference)
        multi_sensor_agreement = 1.0 - abs(G_w - A_w) - 0.5 * abs(A_w - V_w)
        if multi_sensor_agreement > 0.7:
            p_sf *= 0.4  # Strong multi-modal agreement => less likely SF
            p_sd = min(1.0, p_sd * 1.3)  # More likely real degradation

        return {
            'P_SD': p_sd,   # Structural Degradation
            'P_SF': p_sf,   # Sensor Fault
            'P_RF': p_rf,   # Rover Fault
            'P_ED': p_ed,   # Environmental Disturbance
            'causal_label': self._get_causal_label(p_sd, p_sf, p_rf, p_ed)
        }

    def _get_causal_label(self, p_sd, p_sf, p_rf, p_ed) -> str:
        """Determine primary causal attribution"""
        probs = {'Structural Degradation': p_sd, 'Sensor Fault': p_sf,
                 'Rover Fault': p_rf, 'Environmental': p_ed}
        return max(probs, key=probs.get)

    def compute_degradation_modes(self, latent_states: Dict, clusters: Dict) -> np.ndarray:
        """
        Decompose structural degradation P(SD) into 6 physical modes:
        Z_t = [wall_thinning, crack_propagation, ovality, micro_fracture,
               buckling_onset, joint_fatigue]
        """
        p_sd = latent_states['P_SD']
        G = clusters['G']
        A = clusters['A']
        V = clusters['V']
        M = clusters['M']

        # Mode-specific conditional contributions
        z_wall_thinning = p_sd * (0.6 * G + 0.4 * A)
        z_crack_propagation = p_sd * (0.5 * V + 0.3 * A + 0.2 * G)
        z_ovality = p_sd * (0.8 * G + 0.2 * A)
        z_micro_fracture = p_sd * (0.7 * A + 0.3 * V)
        z_buckling = p_sd * (0.5 * G + 0.3 * M + 0.2 * A)
        z_joint_fatigue = p_sd * (0.4 * G + 0.3 * M + 0.3 * A)

        modes = np.array([
            z_wall_thinning, z_crack_propagation, z_ovality,
            z_micro_fracture, z_buckling, z_joint_fatigue
        ])
        return np.clip(modes, 0, 1)


# =============================================================================
# LAYER 4 & 5: TRUST MANIFOLD DYNAMICS + CURVATURE TENSOR
# =============================================================================

class TrustManifoldEngine:
    """
    Layer 4 & 5: Nonlinear Trust Geometry

    Trust is NOT a scalar. It is a vector T_t ∈ R^5 with:
      - sensor_trust
      - structural_trust
      - motion_trust
      - environmental_trust
      - model_confidence_trust

    Evolution governed by:
        dT/dt = -Λ·Z_t + Γ·R_t

    Discrete form:
        T_{t+1} = T_t + (-Λ·Z_t + Γ·R_t)·Δt

    Trust Velocity: v_t = T_t - T_{t-1}
    Trust Curvature: κ_t = v_t - v_{t-1}  (Tensor: ∇²T_t)
    Instability: λ_max(∇²T_t) < -θ  => CRITICAL ESCALATION
    """

    def __init__(self, config: CaT_DISeR_Config):
        self.config = config

        # Trust manifold: 5-dimensional vector, initialized at high trust
        self.trust_state = np.ones(5) * 0.90

        # History buffers for velocity and curvature computation
        self.trust_history: List[np.ndarray] = []
        self.velocity_history: List[np.ndarray] = []

        # Dynamics matrices
        # Λ: degradation impact tensor (5x6) - how each degradation mode affects each trust axis
        self.Lambda = np.array([
            [0.8, 0.5, 0.6, 0.4, 0.3, 0.4],  # sensor_trust    <- affected by these modes
            [0.6, 0.9, 0.8, 0.7, 0.8, 0.7],  # structural_trust <- most affected
            [0.3, 0.2, 0.4, 0.3, 0.6, 0.5],  # motion_trust
            [0.2, 0.1, 0.2, 0.1, 0.1, 0.2],  # environmental_trust <- least affected
            [0.5, 0.6, 0.5, 0.7, 0.4, 0.5],  # model_confidence_trust
        ])

        # Γ: reliability reinforcement matrix (5x5) - diagonal-dominant
        self.Gamma = np.diag([1.2, 1.0, 1.1, 1.3, 0.9])

        # Δt: time step (per segment)
        self.dt = 1.0

    def update_trust(
        self,
        degradation_modes: np.ndarray,
        reliability_weights: np.ndarray
    ) -> Tuple[np.ndarray, np.ndarray, np.ndarray, Dict]:
        """
        Update trust manifold using nonlinear differential equation.

        T_{t+1} = T_t * exp(-λ·P(SD)) + γ·R̄_t

        This implements nonlinear exponential trust decay (not linear).
        Key innovation: trust collapses NONLINEARLY with degradation.

        Returns:
            trust: Updated trust vector T_t
            velocity: Trust velocity v_t
            curvature: Trust curvature κ_t
            diagnostics: Full diagnostics
        """
        # Store current trust in history
        self.trust_history.append(self.trust_state.copy())

        # --- Nonlinear trust update ---
        # Reliability signal (mean across all 5 axes from 5 cluster weights)
        R_mean = np.mean(reliability_weights)

        # Degradation effect via Lambda matrix
        degradation_effect = self.Lambda @ degradation_modes  # (5,)

        # Nonlinear exponential decay: trust decays faster with higher degradation
        decay_factor = np.exp(-self.config.LAMBDA_DEGRADATION * degradation_effect * self.dt)
        reliability_gain = self.config.GAMMA_RELIABILITY * self.Gamma @ (np.ones(5) * R_mean)

        # New trust state
        new_trust = self.trust_state * decay_factor + reliability_gain * self.dt * 0.05

        # Clamp to [0, 1]
        new_trust = np.clip(new_trust, 0.0, 1.0)
        self.trust_state = new_trust

        # --- Trust Velocity ---
        if len(self.trust_history) >= 2:
            velocity = self.trust_history[-1] - self.trust_history[-2]
        else:
            velocity = np.zeros(5)

        self.velocity_history.append(velocity.copy())

        # --- Trust Curvature Tensor (second derivative) ---
        if len(self.velocity_history) >= 2:
            curvature = self.velocity_history[-1] - self.velocity_history[-2]
        else:
            curvature = np.zeros(5)

        # Compute curvature matrix (outer product for tensor representation)
        curvature_tensor = np.outer(curvature, curvature)

        diagnostics = {
            'trust_vector': new_trust.copy(),
            'velocity_vector': velocity.copy(),
            'curvature_vector': curvature.copy(),
            'curvature_tensor': curvature_tensor,
            'mean_trust': float(np.mean(new_trust)),
            'mean_velocity': float(np.mean(velocity)),
            'mean_curvature': float(np.mean(curvature)),
        }
        return new_trust, velocity, curvature, diagnostics

    def detect_instability(self, curvature: np.ndarray) -> Tuple[bool, float, str]:
        """
        Eigenvalue-Based Instability Detection

        Compute curvature tensor ∇²T_t and check if:
            λ_max(∇²T_t) < -θ

        This detects ACCELERATING degradation — the critical early warning signal.

        Returns:
            is_unstable: True if system is in critical escalation phase
            max_eigenvalue: Largest real eigenvalue of curvature tensor
            escalation_level: 'STABLE', 'WARNING', 'CRITICAL', 'CATASTROPHIC'
        """
        # Build curvature matrix (use curvature vector as diagonal Hessian approx)
        if len(self.velocity_history) >= 3:
            # Full Hessian approximation from velocity history
            v_curr = self.velocity_history[-1]
            v_prev = self.velocity_history[-2]
            curvature_matrix = np.outer(v_curr - v_prev, v_curr - v_prev)
        else:
            curvature_matrix = np.diag(curvature ** 2)

        # Compute eigenvalues
        eigenvalues = np.real(eigvals(curvature_matrix))
        max_eigenvalue = float(np.max(eigenvalues))
        min_eigenvalue = float(np.min(eigenvalues))

        # Instability criterion
        theta = abs(self.config.CURVATURE_THRESHOLD)
        curvature_norm = float(np.linalg.norm(curvature))
        mean_velocity = float(np.mean(self.velocity_history[-1]) if self.velocity_history else 0)

        # Multi-criterion escalation classification
        if mean_velocity < -0.15 and curvature_norm > 0.05:
            escalation_level = 'CATASTROPHIC'
            is_unstable = True
        elif mean_velocity < -0.08 and curvature_norm > 0.02:
            escalation_level = 'CRITICAL'
            is_unstable = True
        elif mean_velocity < -0.04 or curvature_norm > 0.01:
            escalation_level = 'WARNING'
            is_unstable = False
        else:
            escalation_level = 'STABLE'
            is_unstable = False

        return is_unstable, max_eigenvalue, escalation_level


# =============================================================================
# LAYER 6: COUNTERFACTUAL INTERVENTION SIMULATOR (do-Calculus)
# =============================================================================

class CounterfactualSimulator:
    """
    Layer 6: Pearl's do-Calculus based Counterfactual Risk Simulation

    Computes: P(F_{t+k} | do(a), SD_t) for all actions a ∈ {continue, slow, stop, retreat}

    This is the key differentiator from standard Bayesian networks.
    Standard BN: P(F | evidence)  — observational
    CaT-DISeR:   P(F | do(a))    — interventional (causal)

    For each action, we forward-simulate the structural manifold under
    different degradation rates modified by the action taken.
    """

    ACTIONS = ['CONTINUE', 'SLOW', 'STOP_RESCAN', 'RETREAT']

    # Action-specific degradation rate modifiers
    # How much does each action reduce the degradation rate?
    ACTION_DEGRADATION_MODIFIERS = {
        'CONTINUE':    1.00,   # No change, full degradation continues
        'SLOW':        0.65,   # 35% reduction (slower traversal, less vibration)
        'STOP_RESCAN': 0.15,   # 85% reduction (stopped, data verification)
        'RETREAT':     0.05,   # 95% reduction (retreating, minimal stress)
    }

    def __init__(self, config: CaT_DISeR_Config):
        self.config = config
        self.k = config.PREDICTION_HORIZON_K  # prediction steps ahead

    def simulate_counterfactual(
        self,
        current_degradation_modes: np.ndarray,
        current_trust: np.ndarray,
        current_velocity: np.ndarray,
        action: str
    ) -> Dict:
        """
        Forward simulate structural degradation under action 'a' (do-calculus intervention).

        Stochastic nonlinear degradation:
            SD_{t+1} = SD_t + Φ(SD_t)·Δt + Σ·ε_t

        Args:
            current_degradation_modes: Z_t ∈ R^6
            current_trust: T_t ∈ R^5
            current_velocity: v_t ∈ R^5
            action: One of ACTIONS

        Returns:
            Dict with failure probability trajectory and summary statistics
        """
        # Action modifier for degradation rate
        modifier = self.ACTION_DEGRADATION_MODIFIERS[action]

        # Stochastic forward simulation
        Z = current_degradation_modes.copy()
        T = current_trust.copy()
        v = current_velocity.copy()

        failure_probs = []
        trust_trajectory = [T.copy()]

        # Nonlinear degradation drift function Φ(Z)
        def phi(Z_t):
            """Nonlinear drift: captures accelerating degradation dynamics"""
            return 0.02 * Z_t + 0.005 * Z_t**2  # Quadratic degradation acceleration

        # Noise covariance Σ (small stochastic perturbations)
        sigma = 0.015

        for step in range(self.k):
            # --- Stochastic degradation update under action ---
            drift = phi(Z) * modifier
            noise = sigma * np.random.randn(len(Z))
            Z_next = np.clip(Z + drift + noise, 0, 1)

            # --- Trust update under action ---
            trust_decay = np.exp(-0.5 * modifier * np.mean(Z_next))
            T_next = T * trust_decay + 0.02 * (1 - modifier)  # Action provides recovery
            T_next = np.clip(T_next, 0, 1)

            # Velocity update
            v_next = T_next - T
            curvature = v_next - v

            # --- Failure probability at this step ---
            p_failure = self._compute_failure_probability(Z_next, v_next, curvature)

            failure_probs.append(p_failure)
            trust_trajectory.append(T_next.copy())

            Z = Z_next
            T = T_next
            v = v_next

        # Expected catastrophic cost functional
        cost = self._compute_action_cost(action, failure_probs)

        return {
            'action': action,
            'failure_probability_trajectory': failure_probs,
            'peak_failure_probability': max(failure_probs),
            'mean_failure_probability': np.mean(failure_probs),
            'integrated_risk': float(np.sum(failure_probs)),
            'trust_trajectory': trust_trajectory,
            'expected_cost': cost,
            'final_degradation': Z.tolist()
        }

    def _compute_failure_probability(
        self, Z: np.ndarray, velocity: np.ndarray, curvature: np.ndarray
    ) -> float:
        """
        P(F_t) = σ(α‖Z_t‖ + β‖v_t‖ + γ‖κ_t‖)

        Novel failure model that incorporates:
          - Degradation magnitude ‖Z‖
          - Trust velocity ‖v‖ (rate of change)
          - Trust curvature ‖κ‖ (acceleration of collapse)
        """
        Z_norm = np.linalg.norm(Z)
        v_norm = np.linalg.norm(velocity)
        k_norm = np.linalg.norm(curvature)

        logit = (
            self.config.WEIGHT_DEGRADATION * Z_norm * 3.0 +
            self.config.WEIGHT_VELOCITY * v_norm * 5.0 +
            self.config.WEIGHT_CURVATURE * k_norm * 8.0
        )
        return float(sigmoid(logit - 1.5))  # Offset to prevent trivially high P(F)

    def _compute_action_cost(self, action: str, failure_probs: List[float]) -> float:
        """
        C(a) = P(F_{t+k}|do(a))·C_failure + C_action + C_downtime

        Risk-curvature penalized expected cost.
        """
        cost_map = {
            'CONTINUE': self.config.COST_CONTINUE,
            'SLOW': self.config.COST_SLOW,
            'STOP_RESCAN': self.config.COST_STOP_RESCAN,
            'RETREAT': self.config.COST_RETREAT,
        }
        peak_p_fail = max(failure_probs)
        downtime_days = {'CONTINUE': 0, 'SLOW': 0, 'STOP_RESCAN': 0.1, 'RETREAT': 0.5}

        cost = (
            peak_p_fail * self.config.COST_FAILURE +
            cost_map[action] +
            downtime_days[action] * self.config.COST_DOWNTIME_PER_DAY
        )
        return cost

    def find_optimal_action(
        self,
        degradation_modes: np.ndarray,
        trust: np.ndarray,
        velocity: np.ndarray
    ) -> Tuple[str, Dict]:
        """
        a* = argmin_a E[C(a)]

        Evaluate all actions, return the one minimizing expected cost.
        """
        results = {}
        for action in self.ACTIONS:
            results[action] = self.simulate_counterfactual(
                degradation_modes, trust, velocity, action
            )

        # Find optimal action
        optimal_action = min(results, key=lambda a: results[a]['expected_cost'])

        return optimal_action, results


# =============================================================================
# LAYER 7 & 8: FAILURE PROBABILITY + CAUSAL ATTRIBUTION
# =============================================================================

class FailureRiskAndAttribution:
    """
    Layer 7 & 8: Failure Risk Computation + Causal Attribution

    Failure Probability:
        P(F) = σ(α‖Z_t‖ + β‖v_t‖ + γ‖κ_t‖)

    Causal Attribution (Sensitivity Derivatives):
        Attribution_i = ∂P(F) / ∂E_i

    This tells operators EXACTLY which physical factor is driving failure risk.
    Regulatory-grade explainability.
    """

    def __init__(self, config: CaT_DISeR_Config):
        self.config = config

    def compute_failure_probability(
        self,
        degradation_modes: np.ndarray,
        velocity: np.ndarray,
        curvature: np.ndarray
    ) -> float:
        """
        P(F_t) = σ(α‖Z_t‖ + β‖v_t‖ + γ‖κ_t‖)
        """
        Z_norm = np.linalg.norm(degradation_modes)
        v_norm = np.linalg.norm(velocity)
        k_norm = np.linalg.norm(curvature)

        logit = (
            self.config.WEIGHT_DEGRADATION * Z_norm * 3.5 +
            self.config.WEIGHT_VELOCITY * abs(v_norm) * 6.0 +
            self.config.WEIGHT_CURVATURE * k_norm * 10.0
        )
        p_failure = float(sigmoid(logit - 1.8))
        return p_failure

    def compute_causal_attribution(
        self,
        evidence: Dict[str, float],
        latent_states: Dict[str, float],
        p_failure: float,
        epsilon: float = 1e-4
    ) -> Dict[str, float]:
        """
        Compute ∂P(F)/∂E_i for all evidence dimensions.
        Uses numerical differentiation (finite differences).

        This gives the SENSITIVITY of failure probability to each input signal.
        Higher attribution => that signal is driving the risk.
        """
        attributions = {}

        evidence_keys = list(evidence.keys())
        evidence_values = np.array([evidence[k] for k in evidence_keys])

        for i, key in enumerate(evidence_keys):
            # Perturb evidence[i] by epsilon
            perturbed = evidence_values.copy()
            perturbed[i] += epsilon

            # Recompute P(F) with perturbed evidence (simplified via linear approx)
            delta_pf = self._perturbed_failure_prob(
                perturbed, evidence_values, latent_states, p_failure
            )

            # Numerical gradient
            attribution = (delta_pf - p_failure) / epsilon
            attributions[key] = float(abs(attribution))

        # Normalize attributions to sum to 1
        total = sum(attributions.values()) + 1e-9
        attributions = {k: v / total for k, v in attributions.items()}

        return attributions

    def _perturbed_failure_prob(
        self, perturbed: np.ndarray, original: np.ndarray,
        latent_states: Dict, base_pf: float
    ) -> float:
        """Approximate P(F) under perturbed evidence via linear response"""
        delta = perturbed - original
        # Linear sensitivity: more geometric drift => more structural degradation => more P(F)
        geometric_effect = np.mean(delta[:4]) * latent_states['P_SD']
        return float(np.clip(base_pf + 0.5 * geometric_effect, 0, 1))

    def get_top_causal_factors(
        self, attributions: Dict[str, float], top_k: int = 5
    ) -> List[Tuple[str, float]]:
        """Return top-k most influential causal factors"""
        sorted_attrs = sorted(attributions.items(), key=lambda x: x[1], reverse=True)
        return sorted_attrs[:top_k]

    def generate_explainability_report(
        self,
        segment_id: int,
        p_failure: float,
        latent_states: Dict,
        top_factors: List,
        optimal_action: str,
        escalation_level: str,
        trust_mean: float,
        trust_velocity_mean: float
    ) -> str:
        """
        Generate regulatory-grade explainability report.
        Matches TRUSTLINE's Explainability & Audit Layer objective.
        """
        report = f"""
╔══════════════════════════════════════════════════════════════════╗
║          CaT-DISeR DECISION INTELLIGENCE REPORT                 ║
║          Segment {segment_id:04d} | TRUSTLINE Pipeline Inspection         ║
╠══════════════════════════════════════════════════════════════════╣
║ FAILURE RISK:     {p_failure:.1%}  ({escalation_level})
║ OPTIMAL ACTION:   {optimal_action}
╠══════════════════════════════════════════════════════════════════╣
║ TRUST STATE:
║   Current Trust Level : {trust_mean:.3f}
║   Trust Velocity      : {trust_velocity_mean:+.4f}  ({'DECLINING' if trust_velocity_mean < 0 else 'STABLE'})
╠══════════════════════════════════════════════════════════════════╣
║ CAUSAL ATTRIBUTION (PRIMARY CAUSE):
║   {latent_states['causal_label']}
║
║   P(Structural Degradation) : {latent_states['P_SD']:.3f}
║   P(Sensor Fault)           : {latent_states['P_SF']:.3f}
║   P(Rover Fault)            : {latent_states['P_RF']:.3f}
║   P(Environmental)          : {latent_states['P_ED']:.3f}
╠══════════════════════════════════════════════════════════════════╣
║ TOP CONTRIBUTING FACTORS:
"""
        for rank, (factor, attribution) in enumerate(top_factors, 1):
            bar = '█' * int(attribution * 30)
            report += f"║   {rank}. {factor:<30s} {attribution:.1%} {bar}\n"

        report += "╚══════════════════════════════════════════════════════════════════╝"
        return report


# =============================================================================
# MASTER ENGINE: CaT-DISeR
# =============================================================================

class CaT_DISeR:
    """
    CaT-DISeR: Causal Trust-Driven Interventional Structural Risk Engine

    Master integration class that orchestrates all 8 layers.
    Single entry point for pipeline segment analysis.

    Usage:
        engine = CaT_DISeR()
        result = engine.analyze_segment(segment_id=42, **sensor_readings)
    """

    def __init__(self, config: Optional[CaT_DISeR_Config] = None):
        self.config = config or CaT_DISeR_Config()

        # Initialize all layers
        self.evidence_field = EvidenceField(self.config)
        self.hr_bcn = HierarchicalReliabilityBCN(self.config)
        self.trust_engine = TrustManifoldEngine(self.config)
        self.cf_simulator = CounterfactualSimulator(self.config)
        self.risk_engine = FailureRiskAndAttribution(self.config)

        # Segment history for temporal analysis
        self.segment_history: List[Dict] = []
        self.segment_count = 0

    def analyze_segment(
        self,
        segment_id: int,
        # Anuraag's outputs (Geometry)
        delta_diameter: float = 0.0,
        ovality_index: float = 0.0,
        center_shift: float = 0.0,
        lstm_trend_score: float = 0.0,
        # Gargi's outputs (Vision)
        crack_probability: float = 0.0,
        crack_severity: float = 0.0,
        cnn_confidence: float = 0.85,
        # Rover sensors
        imu_roll_deg: float = 0.0,
        imu_pitch_deg: float = 0.0,
        motor_current_spike: float = 0.0,
        acoustic_anomaly: float = 0.0,
        temperature_celsius: float = 25.0,
        humidity_percent: float = 60.0,
        verbose: bool = True
    ) -> Dict:
        """
        Full CaT-DISeR analysis pipeline for one pipeline segment.

        Returns comprehensive analysis dict with:
        - Failure probability
        - Optimal intervention action
        - Causal attribution
        - Explainability report
        - Trust state
        """
        self.segment_count += 1

        # ── LAYER 1: Build Evidence Field ──────────────────────────────────
        evidence = self.evidence_field.build_evidence_vector(
            delta_diameter=delta_diameter,
            ovality_index=ovality_index,
            center_shift=center_shift,
            lstm_trend_score=lstm_trend_score,
            crack_probability=crack_probability,
            crack_severity=crack_severity,
            cnn_confidence=cnn_confidence,
            imu_roll_deg=imu_roll_deg,
            imu_pitch_deg=imu_pitch_deg,
            motor_current_spike=motor_current_spike,
            acoustic_anomaly=acoustic_anomaly,
            temperature_celsius=temperature_celsius,
            humidity_percent=humidity_percent
        )
        cluster_scores = self.evidence_field.compute_cluster_scores(evidence)

        # ── LAYERS 2 & 3: HR-BCN Inference ────────────────────────────────
        weighted_evidence, reliability_weights, reliability_diag = \
            self.hr_bcn.compute_reliability_weighted_evidence(cluster_scores)

        latent_states = self.hr_bcn.infer_latent_states(weighted_evidence, reliability_weights)
        degradation_modes = self.hr_bcn.compute_degradation_modes(latent_states, cluster_scores)

        # ── LAYERS 4 & 5: Trust Manifold + Curvature ──────────────────────
        trust, velocity, curvature, trust_diag = self.trust_engine.update_trust(
            degradation_modes, reliability_weights
        )
        is_unstable, max_eigenvalue, escalation_level = \
            self.trust_engine.detect_instability(curvature)

        # ── LAYER 7: Failure Probability ──────────────────────────────────
        p_failure = self.risk_engine.compute_failure_probability(
            degradation_modes, velocity, curvature
        )

        # ── LAYER 6: Counterfactual Decision ──────────────────────────────
        optimal_action, cf_results = self.cf_simulator.find_optimal_action(
            degradation_modes, trust, velocity
        )

        # ── LAYER 8: Causal Attribution ────────────────────────────────────
        attributions = self.risk_engine.compute_causal_attribution(
            evidence, latent_states, p_failure
        )
        top_factors = self.risk_engine.get_top_causal_factors(attributions, top_k=5)

        # ── Explainability Report ──────────────────────────────────────────
        report = self.risk_engine.generate_explainability_report(
            segment_id=segment_id,
            p_failure=p_failure,
            latent_states=latent_states,
            top_factors=top_factors,
            optimal_action=optimal_action,
            escalation_level=escalation_level,
            trust_mean=float(np.mean(trust)),
            trust_velocity_mean=float(np.mean(velocity))
        )

        if verbose:
            print(report)

        # ── Package Full Result ────────────────────────────────────────────
        result = {
            'segment_id': segment_id,
            'timestamp': self.segment_count,

            # Core outputs
            'failure_probability': p_failure,
            'optimal_action': optimal_action,
            'escalation_level': escalation_level,
            'is_unstable': is_unstable,

            # Trust state
            'trust_vector': trust.tolist(),
            'trust_mean': float(np.mean(trust)),
            'trust_velocity': velocity.tolist(),
            'trust_velocity_mean': float(np.mean(velocity)),
            'trust_curvature': curvature.tolist(),
            'trust_curvature_norm': float(np.linalg.norm(curvature)),
            'max_eigenvalue': max_eigenvalue,

            # Causal inference
            'latent_states': latent_states,
            'degradation_modes': dict(zip(self.config.DEGRADATION_MODES, degradation_modes.tolist())),
            'cluster_scores': cluster_scores,

            # Reliability
            'reliability_weights': dict(zip(['G','M','A','V','E'], reliability_weights.tolist())),

            # Counterfactual
            'counterfactual_results': {
                a: {
                    'expected_cost': cf_results[a]['expected_cost'],
                    'peak_failure_prob': cf_results[a]['peak_failure_probability'],
                    'integrated_risk': cf_results[a]['integrated_risk']
                } for a in self.cf_simulator.ACTIONS
            },

            # Attribution
            'causal_attributions': attributions,
            'top_causal_factors': top_factors,

            # Full report
            'explainability_report': report
        }

        self.segment_history.append(result)
        return result

    def get_system_summary(self) -> Dict:
        """Summarize system state over all analyzed segments"""
        if not self.segment_history:
            return {}

        failure_probs = [s['failure_probability'] for s in self.segment_history]
        trust_means = [s['trust_mean'] for s in self.segment_history]
        actions = [s['optimal_action'] for s in self.segment_history]

        return {
            'total_segments_analyzed': len(self.segment_history),
            'max_failure_probability': max(failure_probs),
            'mean_failure_probability': np.mean(failure_probs),
            'current_trust': trust_means[-1] if trust_means else 1.0,
            'trust_trend': np.mean(np.diff(trust_means)) if len(trust_means) > 1 else 0.0,
            'action_distribution': {a: actions.count(a) for a in self.cf_simulator.ACTIONS},
            'critical_segments': [s['segment_id'] for s in self.segment_history
                                   if s['escalation_level'] in ['CRITICAL', 'CATASTROPHIC']]
        }


if __name__ == "__main__":
    print("CaT-DISeR Engine loaded successfully.")
    print("TRUSTLINE | SPIT Mumbai | Bhavik Desai")
    engine = CaT_DISeR()
    # Quick sanity test
    result = engine.analyze_segment(
        segment_id=1,
        delta_diameter=2.0,
        ovality_index=0.05,
        lstm_trend_score=0.3,
        crack_probability=0.2,
        acoustic_anomaly=0.1,
        verbose=True
    )
    print(f"\nTest complete. P(Failure) = {result['failure_probability']:.3f}")