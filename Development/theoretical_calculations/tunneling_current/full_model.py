"""
Tunneling current density: numerical WKB integration, image-charge barrier, and the self-consistent model with space
charge and exchange-correlation, with the Simmons formulas as a cross-check.

References:
    P. Zhang, "Scaling for quantum tunneling current in nano- and subnano-scale plasmonic junctions",
        Sci. Rep. 5, 9826 (2015), doi:10.1038/srep09826.
    J. G. Simmons, "Generalized formula for the electric tunnel effect between similar electrodes separated by a thin
        insulating film", J. Appl. Phys. 34, 1793 (1963), doi:10.1063/1.1702682.
    P. A. M. Dirac, "Note on exchange phenomena in the Thomas atom", Proc. Camb. Phil. Soc. 26, 376 (1930).
    J. P. Perdew, Y. Wang, "Accurate and simple analytic representation of the electron-gas correlation energy",
        Phys. Rev. B 45, 13244 (1992).
"""
import matplotlib.pyplot as plt
import numpy as np
from scipy.constants import e, hbar, m_e, k, pi, c, epsilon_0, physical_constants
from scipy.integrate import quad, solve_bvp
from scipy.optimize import brentq
from scipy.interpolate import interp1d

# Physical constants derived from scipy
a0 = physical_constants['Bohr radius'][0]    # 5.292e-11 m  (Bohr radius)
EH = physical_constants['Hartree energy'][0] # 4.360e-18 J  (27.2 eV, Hartree energy)


class TunnelingCurrent:
    """
    Calculates the current density in a tunneling junction
    based on the WKB approximation for the transmission coefficient.
    """

    def __init__(self, Ef, W, d):
        """
        Initializes the TunnelingCurrent object with system parameters.

        :param Ef: Fermi energy (J)
        :param W: Work function (J)
        :param d: Barrier thickness (m)
        :param T: Temperature (K)
        """
        self.Ef = Ef * e  # Fermi energy (J)
        self.W = W * e  # Work function (J)
        self.d = d * 1e-9  # Barrier thickness (m)
        self.T = 300  # Temperature (K)
        self.V = 0.0  # Bias voltage (V), set to 0.0 initially

    def set_bias_voltage(self, V):
        """Sets the bias voltage V for subsequent calculations."""
        self.V = V

    # --- Potential and Transmission ---

    def phi(self, x):
        """Calculates the potential barrier height at position x (0 <= x <= d)."""
        # Linear drop of the potential barrier due to the applied voltage V
        return self.Ef + self.W - x * e * self.V / self.d

    def transmission_coefficient(self, Ex):
        """
        Calculates the transmission coefficient T(Ex) using the WKB approximation.
        Ex is the total energy of the electron in x direction.
        """
        phi_0 = self.phi(0)  # Potential at x=0
        phi_d = self.phi(self.d)  # Potential at x=d

        if self.V == 0:
            if Ex < phi_0:
                return np.exp(-2 * self.d * np.sqrt(2 * m_e * (phi_0 - Ex)) / hbar)
            else:
                return 1

        # Pre-factor for WKB exponent (correct)
        pre_factor = 4 * np.sqrt(2 * m_e) * self.d / (3 * hbar * e * self.V)

        if Ex < phi_d:  # Trapezoidal Barrier (tunneling region)
            # The WKB exponent must be positive: (Larger term) - (Smaller term)
            exponent = pre_factor * ((phi_0 - Ex) ** 1.5 - (phi_d - Ex) ** 1.5)
            if exponent < 0:
                raise ValueError

            return np.exp(-exponent)

        elif Ex > phi_0:  # Electron energy is above the entire barrier
            return 1.0

        else:  # Triangular Barrier (Ex is between phi_d and phi_0)
            # Only tunnel through the part of the barrier from x=0 to where phi(x)=Ex
            # The exponent is proportional to (phi_0 - Ex)^1.5
            exponent = pre_factor * (phi_0 - Ex) ** 1.5

            if exponent < 0:
                raise ValueError

            return np.exp(-exponent)

    # --- Electron Number Density (n_x(Ex)) ---

    def electron_number_electrode1(self, Ex):
        """Electron number density incident from Electrode 1."""

        m = m_e

        prefactor = m * k * self.T / (2 * pi ** 2 * hbar ** 3)
        x = -(Ex - self.Ef) / (k * self.T)
        if x > 50:
            logterm = x
        else:
            logterm = np.log(1 + np.exp(x))
        return prefactor * logterm

    def electron_number_electrode2(self, Ex):
        """Electron number density incident from Electrode 2."""
        m = m_e

        prefactor = m * k * self.T / (2 * pi ** 2 * hbar ** 3)
        x = -(Ex + e * self.V - self.Ef) / (k * self.T)
        if x > 50:
            logterm = x
        else:
            logterm = np.log(1 + np.exp(x))
        return prefactor * logterm

    # --- Integrands and Current Density ---

    def integrand_1(self, Ex):
        if Ex < 0:
            Ex = 0

        """Integrand for current from Electrode 1 to 2: n1(Ex) * T(Ex)"""
        return self.electron_number_electrode1(Ex) * self.transmission_coefficient(Ex)

    def integrand_2(self, Ex):
        if Ex < 0:
            Ex = 0
        """Integrand for current from Electrode 2 to 1: n2(Ex) * T(Ex)"""
        return self.electron_number_electrode2(Ex) * self.transmission_coefficient(Ex)

    def current_density_electrode1(self):
        """Calculates current density from 1 to 2: J1"""
        E_max = self.Ef + e
        # The integration should start from 0 up to a value far above the barrier, np.inf is used here.
        result, error = quad(self.integrand_1, 0, E_max)
        return result

    def current_density_electrode2(self):
        """Calculates current density from 2 to 1: J2"""
        E_max = self.Ef - e * (self.V - 2)

        result, error = quad(self.integrand_2, -e * self.V, E_max)
        return result

    def total_current_density(self, V):
        """Total current density: J = J1 - J2"""
        # A check for V=0 is needed as the transmission_coefficient function is singular there
        # and has a different analytic form for the WKB exponent.
        self.set_bias_voltage(V)

        J1 = e * self.current_density_electrode1()
        J2 = e * self.current_density_electrode2()

        return (J1 - J2) / 1e4  # convert to A/cm^2

    # =========================================================================
    # Model A helpers: numerical WKB + image charge
    # =========================================================================

    def _numerical_wkb(self, Ex, phi_func):
        """
        Numerically compute the WKB transmission coefficient T(Ex) for an
        arbitrary barrier shape phi_func(x) [Joules].

        Uses brentq to find classical turning points and quad to integrate the
        WKB exponent.  Image-charge barriers diverge at the electrodes, so
        turning-point search is clamped to [x_min, d-x_min].
        """
        x_min = 5e-11  # 0.5 Å — avoids singularity of image potential at electrodes

        phi_0 = phi_func(x_min)
        phi_d = phi_func(self.d - x_min)

        # Above entire barrier: fully transmitted
        if Ex >= phi_0:
            return 1.0

        # Find right turning point x2 (barrier drops to Ex on anode side)
        if Ex >= phi_d:
            # Triangular barrier: barrier already below Ex at anode — x2 inside [x_min, d]
            try:
                x2 = brentq(lambda x: phi_func(x) - Ex, x_min, self.d - x_min)
            except ValueError:
                x2 = self.d - x_min
            x1 = x_min
        else:
            # Trapezoidal barrier: barrier above Ex at both ends
            x1 = x_min
            x2 = self.d - x_min

        integrand = lambda x: np.sqrt(max(2.0 * m_e * (phi_func(x) - Ex), 0.0))
        wkb_exp, _ = quad(integrand, x1, x2, limit=100)
        return np.exp(-2.0 * wkb_exp / hbar)

    def _image_charge_potential(self, x, eps_r=1.0, N_terms=10):
        """
        Classical image-charge potential energy at position x (metres) inside
        a planar MIM gap of width d.

        Φ_image(x) = -(e²/8πε₀εr) × [ 1/(2x) + Σ_{n=1}^{N} (nD/(n²D²-x²) - 1/(nD)) ]

        x must satisfy 0 < x < d.  The series converges for N_terms ≥ 10 at
        typical STM gap dimensions (d = 0.5–2 nm).
        """
        D = self.d
        prefactor = -(e ** 2) / (8.0 * pi * epsilon_0 * eps_r)
        series = sum(
            n * D / (n ** 2 * D ** 2 - x ** 2) - 1.0 / (n * D)
            for n in range(1, N_terms + 1)
        )
        return prefactor * (1.0 / (2.0 * x) + series)

    def _phi_with_image(self, x, V, eps_r=1.0, N_terms=10):
        """Full barrier with linear potential drop plus image charge [Joules]."""
        x_clamped = np.clip(x, 5e-11, self.d - 5e-11)
        phi_linear = self.Ef + self.W - x_clamped * e * V / self.d
        return phi_linear + self._image_charge_potential(x_clamped, eps_r, N_terms)

    def current_density_image_charge(self, V, eps_r=1.0, N_terms=10):
        """
        Model A — Direct integration with image charge correction.

        Same Fermi-Dirac supply functions as the base model but uses the
        full barrier Φ(x) = linear + Φ_image(x) and numerical WKB.
        Returns J_net in A/cm².
        """
        self.set_bias_voltage(V)
        phi_func = lambda x: self._phi_with_image(x, V, eps_r, N_terms)

        def integrand_A1(Ex):
            if Ex < 0:
                Ex = 0.0
            return self.electron_number_electrode1(Ex) * self._numerical_wkb(Ex, phi_func)

        def integrand_A2(Ex):
            if Ex < 0:
                Ex = 0.0
            return self.electron_number_electrode2(Ex) * self._numerical_wkb(Ex, phi_func)

        E_max1 = self.Ef + e
        E_max2 = self.Ef - e * (V - 2)
        J1, _ = quad(integrand_A1, 0, E_max1, limit=100)
        J2, _ = quad(integrand_A2, max(-e * V, -5 * e), E_max2, limit=100)
        return (e * J1 - e * J2) / 1e4  # A/cm²

    # =========================================================================
    # SCM infrastructure (Models B and C)
    # =========================================================================

    def _scm_constants(self, V):
        """
        Pre-compute the dimensionless and SI normalisation constants used in
        Zhang (2015) eqs (9)–(13) for a given bias voltage V [volts].
        """
        V = max(V, 1e-3)  # avoid division by zero
        eVg = e * V
        lam0 = np.sqrt(hbar ** 2 / (2.0 * e * m_e * V))      # characteristic length [m]
        lam = self.d / lam0                                     # λ (dimensionless)
        phi_g = eVg / EH                                        # φg = eVg/EH
        n0 = (2.0 * epsilon_0 / (3.0 * e)) * V / self.d ** 2  # reference density [m⁻³]
        JCL = ((4.0 / 9.0) * epsilon_0
               * np.sqrt(2.0 * e / m_e)
               * V ** 1.5 / self.d ** 2)                       # Child-Langmuir [A/m²]
        T_bar = k * self.T / eVg                                # T̄ = kBT/eVg
        return dict(eVg=eVg, lam=lam, phi_g=phi_g,
                    n0=n0, JCL=JCL, T_bar=T_bar)

    def _compute_gamma_pair(self, phi_func, consts, V):
        """
        Compute normalised current densities (γ₁, γ₂) from paper eqs (12)-(13).

        D(Ēx) is precomputed on a grid and interpolated inside the integrands
        to avoid triple-nested numerical integration.
        """
        eVg = consts['eVg']
        lam = consts['lam']
        phi_g = consts['phi_g']
        T_bar = consts['T_bar']
        prefactor = (9.0 * lam ** 2) / (4.0 * pi * np.sqrt(2.0 * phi_g))

        Ef_bar = self.Ef / eVg
        # Integration window: Fermi functions vanish outside [lo, hi]
        lo = max(-5.0 * T_bar, -Ef_bar - 1.0)  # don't go too far negative
        hi = Ef_bar + 5.0 * T_bar

        # Precompute D on 120 evenly-spaced normalised energy nodes
        Ex_bar_grid = np.linspace(lo, hi, 120)
        D_grid = np.array([self._numerical_wkb(Eb * eVg, phi_func)
                           for Eb in Ex_bar_grid])
        D_interp = lambda Eb: float(np.interp(Eb, Ex_bar_grid, D_grid))

        def integrand_g1(Ex_bar):
            arg = -Ex_bar / T_bar
            log_term = arg if arg > 50 else np.log(1.0 + np.exp(arg))
            return log_term * D_interp(Ex_bar)

        def integrand_g2(Ex_bar):
            arg = -(Ex_bar + 1.0) / T_bar
            log_term = arg if arg > 50 else np.log(1.0 + np.exp(arg))
            return log_term * D_interp(Ex_bar)

        g1, _ = quad(integrand_g1, lo, hi, limit=100)
        g2, _ = quad(integrand_g2, lo, hi, limit=100)
        gamma1 = prefactor * T_bar * g1
        gamma2 = prefactor * T_bar * g2
        # Physical: both must be non-negative
        return max(gamma1, 0.0), max(gamma2, 0.0)

    def _solve_scm_bvp(self, consts, gamma_net, gamma1, gamma2, eps_r=1.0):
        """
        Solve the coupled Schrödinger–Poisson BVP (Zhang 2015 eqs 9-10) for
        one SCM iteration using scipy.integrate.solve_bvp.

        State vector: y = [q, q', φ, φ']

        Boundary conditions (eqs 11a–11d, Ē₀=0):
          φ(0) = 0,  φ(1) = 1
          q'(0) = 0  (E₀=0 emission: zero longitudinal momentum at cathode)
          q(1) = √{(2/3)[γ₁+γ₂+2√(γ₁γ₂)cos(2λ)]}

        Returns (x_bar, phi_bar, q_bar) arrays on the solve_bvp mesh.
        """
        lam = consts['lam']

        # Boundary value for q at x̄=1 (eq 11c, Ē₀=0)
        inner = (2.0 / 3.0) * (gamma1 + gamma2
                                + 2.0 * np.sqrt(max(gamma1 * gamma2, 0.0))
                                * np.cos(2.0 * lam))
        if inner < 0:
            inner = 0.0  # breakdown of Ē₀=0 approximation — clamp
        q1_bc = np.sqrt(inner)
        q1_bc = max(q1_bc, 1e-20)  # prevent zero BC

        def bvp_rhs(x_bar, y):
            q, dq, phi, dphi = y
            q_safe = np.where(np.abs(q) < 1e-30, 1e-30, q)
            # Eq (9): d²q/dx̄² = -λ²[φ - (4/9)(γ_net²/q⁴)] q,  Ē₀=0
            d2q = -lam ** 2 * (phi - (4.0 / 9.0) * (gamma_net ** 2 / q_safe ** 4)) * q
            # Eq (10): d²φ/dx̄² = (2/3εr) q²
            d2phi = (2.0 / (3.0 * eps_r)) * q ** 2
            return np.vstack([dq, d2q, dphi, d2phi])

        def bvp_bc(ya, yb):
            return np.array([
                ya[2],           # φ(0) = 0
                yb[2] - 1.0,     # φ(1) = 1
                ya[1],           # q'(0) = 0
                yb[0] - q1_bc,   # q(1) = q1_bc
            ])

        # Initial mesh and guess: constant q = q1_bc, linear φ = x̄
        x_init = np.linspace(0.0, 1.0, 50)
        y_init = np.zeros((4, x_init.size))
        y_init[0] = q1_bc    # q constant
        y_init[2] = x_init   # φ linear

        sol = solve_bvp(bvp_rhs, bvp_bc, x_init, y_init, tol=1e-4, max_nodes=500)
        if not sol.success:
            raise RuntimeError(f"SCM BVP did not converge: {sol.message}")
        return sol.x, sol.y[2], sol.y[0]  # x̄, φ̄, q̄

    def _build_barrier_from_profile(self, phi_bar, x_bar, consts, V,
                                    phi_xc_func=None):
        """
        Reconstruct the full physical barrier Φ(x) [Joules] from the normalised
        electrostatic profile φ(x̄) solved by the BVP.

        Φ(x) = Ef + W - eVg × φ(x/d)  [+ Φ_xc(x) for Model C]

        Returns a callable phi_func(x) → Joules.
        """
        eVg = consts['eVg']
        phi_interp = interp1d(x_bar * self.d, phi_bar, kind='cubic',
                              bounds_error=False, fill_value=(phi_bar[0], phi_bar[-1]))

        def phi_func(x):
            x = np.clip(x, 0.0, self.d)
            barrier = self.Ef + self.W - eVg * phi_interp(x)
            if phi_xc_func is not None:
                barrier = barrier + phi_xc_func(x)
            return float(barrier)

        return phi_func

    def current_density_scm(self, V, eps_r=1.0, max_iter=20, tol=1e-4, damping=0.5):
        """
        Model B — Self-consistent model (SCM) without exchange-correlation.

        Iteratively solves the coupled Schrödinger–Poisson equations (Zhang 2015
        eqs 9-10) until the net normalised current γ_net converges.
        Returns J_net in A/cm².
        """
        V = max(V, 1e-3)
        consts = self._scm_constants(V)
        self.set_bias_voltage(V)

        # Initial barrier: same linear profile as the base model
        phi_func = lambda x: self.Ef + self.W - x * e * V / self.d

        # Initial γ₁, γ₂ from direct integration with current (linear) barrier
        gamma1, gamma2 = self._compute_gamma_pair(phi_func, consts, V)
        gamma_net = gamma1 - gamma2

        for iteration in range(max_iter):
            # Solve BVP with current γ estimates
            x_bar, phi_bar, q_bar = self._solve_scm_bvp(
                consts, gamma_net, gamma1, gamma2, eps_r)

            # Reconstruct physical barrier from updated electrostatic profile
            phi_func_new = self._build_barrier_from_profile(
                phi_bar, x_bar, consts, V)

            # Recompute γ₁, γ₂ with the updated barrier
            gamma1_new, gamma2_new = self._compute_gamma_pair(
                phi_func_new, consts, V)
            gamma_net_new = gamma1_new - gamma2_new

            # Check convergence
            denom = abs(gamma_net) + 1e-30
            if abs(gamma_net_new - gamma_net) / denom < tol:
                gamma1, gamma2 = gamma1_new, gamma2_new
                gamma_net = gamma_net_new
                break

            # Damped update (linear mixing)
            gamma1 = (1.0 - damping) * gamma1 + damping * gamma1_new
            gamma2 = (1.0 - damping) * gamma2 + damping * gamma2_new
            gamma_net = gamma1 - gamma2

        J_net = (gamma1 - gamma2) * consts['JCL']  # A/m²
        return J_net / 1e4  # A/cm²

    # =========================================================================
    # Model C: Full SCM with LDA exchange-correlation
    # =========================================================================

    def _xc_potential(self, q_bar, x_bar, consts):
        """
        Compute the Kohn-Sham LDA exchange-correlation potential Φ_xc(x).

        Uses the Dirac (1930) exchange and Perdew-Wang (1992) correlation
        functionals.  Returns a callable phi_xc(x) → Joules.
        """
        n0 = consts['n0']

        # Local electron density: n(x) = n₀ × q(x̄)²
        n_vals = n0 * q_bar ** 2
        n_vals = np.maximum(n_vals, 1e-20)  # clamp: avoid n=0 singularity

        # Local Seitz radius: (4π/3) n rs³ a₀³ = 1  →  rs = (3/(4π n))^{1/3} / a₀
        rs = (3.0 / (4.0 * pi * n_vals)) ** (1.0 / 3.0) / a0

        # --- Dirac exchange ---
        eps_x = -(3.0 / 4.0) * (3.0 / (2.0 * pi)) ** (2.0 / 3.0) / rs
        deps_x_drs = (3.0 / 4.0) * (3.0 / (2.0 * pi)) ** (2.0 / 3.0) / rs ** 2

        # --- Perdew-Wang correlation ---
        A = 0.031091; a1 = 0.21370
        b1 = 7.5957;  b2 = 3.5876; b3 = 1.6382; b4 = 0.49294; cc = 1.7
        kappa = (b1 * np.sqrt(rs) + b2 * rs
                 + b3 * rs ** 1.5 + b4 * rs ** (cc + 1))
        eps_c = -2.0 * A * (1.0 + a1 * rs) * np.log(1.0 + 1.0 / (2.0 * kappa))

        dkappa_drs = (b1 / (2.0 * np.sqrt(rs)) + b2
                      + 1.5 * b3 * np.sqrt(rs) + (cc + 1.0) * b4 * rs ** cc)
        deps_c_drs = -2.0 * A * (
            a1 * np.log(1.0 + 1.0 / (2.0 * kappa))
            + (1.0 + a1 * rs)
            * (-1.0 / (2.0 * kappa * (2.0 * kappa + 1.0)))
            * 2.0 * dkappa_drs
        )

        eps_xc = eps_x + eps_c
        deps_xc_drs = deps_x_drs + deps_c_drs

        # Kohn-Sham Vxc: Φ_xc = (ε_xc - (rs/3) dε_xc/drs) × EH  [Joules]
        phi_xc_vals = (eps_xc - (rs / 3.0) * deps_xc_drs) * EH

        # Build spatial interpolant (x in metres)
        x_phys = x_bar * self.d
        phi_xc_interp = interp1d(x_phys, phi_xc_vals, kind='cubic',
                                  bounds_error=False,
                                  fill_value=(phi_xc_vals[0], phi_xc_vals[-1]))
        return lambda x: float(phi_xc_interp(np.clip(x, 0.0, self.d)))

    def current_density_scm_xc(self, V, eps_r=1.0, max_iter=20, tol=1e-4,
                                damping=0.3):
        """
        Model C — Full SCM with Kohn-Sham LDA exchange-correlation.

        Identical to current_density_scm but adds Φ_xc(x) to the barrier after
        each BVP solve, implementing the full self-consistent model from Zhang
        (2015) eqs (9)-(13) with both space charge and exchange-correlation.
        Returns J_net in A/cm².
        """
        V = max(V, 1e-3)
        consts = self._scm_constants(V)
        self.set_bias_voltage(V)

        phi_func = lambda x: self.Ef + self.W - x * e * V / self.d

        gamma1, gamma2 = self._compute_gamma_pair(phi_func, consts, V)
        gamma_net = gamma1 - gamma2

        for iteration in range(max_iter):
            x_bar, phi_bar, q_bar = self._solve_scm_bvp(
                consts, gamma_net, gamma1, gamma2, eps_r)

            # Compute Φ_xc from the current electron density profile
            phi_xc_func = self._xc_potential(q_bar, x_bar, consts)

            phi_func_new = self._build_barrier_from_profile(
                phi_bar, x_bar, consts, V, phi_xc_func=phi_xc_func)

            gamma1_new, gamma2_new = self._compute_gamma_pair(
                phi_func_new, consts, V)
            gamma_net_new = gamma1_new - gamma2_new

            denom = abs(gamma_net) + 1e-30
            if abs(gamma_net_new - gamma_net) / denom < tol:
                gamma1, gamma2 = gamma1_new, gamma2_new
                gamma_net = gamma_net_new
                break

            gamma1 = (1.0 - damping) * gamma1 + damping * gamma1_new
            gamma2 = (1.0 - damping) * gamma2 + damping * gamma2_new
            gamma_net = gamma1 - gamma2

        J_net = (gamma1 - gamma2) * consts['JCL']
        return J_net / 1e4

    def simplified_Simmons(self, V):
        phi_0 = self.W / e
        D = self.d * 1e10
        x1 = 6 / (2 * phi_0)
        x2 = D - x1
        delta_x = x2 - x1
        phi_l = phi_0 - (5.75 / (2 * delta_x)) * np.log(x2 * (D - x1) / (x1 * (D - x2)))

        return 3.16 * 1e10 / delta_x * np.sqrt(phi_l) * V * np.exp(-1.025 * delta_x * np.sqrt(phi_l)) * (
                    1 + 3e-9 * delta_x ** 2 * 300 ** 2 / phi_l)

    def Simmons(self, V):
        phi_0 = self.W / e
        D = self.d * 1e10
        x1 = 3 / phi_0
        if V <= phi_0:
            x2 = D * (1 - 46 / (6 * phi_0 * D + 20 - 4 * V * D)) + x1
        else:
            x2 = (phi_0 * D - 14) / V
        delta_x = x2 - x1
        phi_i = phi_0 - (V / (2 * D)) * (x1 + x2) - (5.75 / (2 * delta_x)) * np.log(x2 * (D - x1) / (x1 * (D - x2)))
        return (6.2 * 1e10 / delta_x ** 2) * (phi_i * np.exp(-1.025 * delta_x * np.sqrt(phi_i)) - (phi_i + V) * np.exp(
            -1.025 * delta_x * np.sqrt(phi_i + V))) * (1 + 3e-9 * delta_x ** 2 * 300 ** 2 / phi_i)

    # --- Plotting Method ---

    def plot_current_voltage(self, V_min, V_max, num_points=50):
        """
        Plots the total current density J vs. the bias voltage V.

        :param V_min: Minimum bias voltage (V)
        :param V_max: Maximum bias voltage (V)
        :param num_points: Number of points to calculate
        """
        # Generate an array of voltage values
        V_values = np.geomspace(V_min, V_max, num_points)
        J_values = []
        J_values2 = []
        J_values3 = []

        print(f"Calculating current for {num_points} voltage points...")

        # Calculate current density for each voltage
        for V in V_values:
            # Set the voltage for the class instance

            # Calculate the total current density
            J_values.append(self.total_current_density(V))
            J_values2.append(self.simplified_Simmons(V))
            J_values3.append(self.Simmons(V))

        # Plotting
        plt.figure()
        plt.loglog(V_values, J_values, label=r'$J(V)$ WKB direct integration')
        plt.loglog(V_values, J_values2, label=f'$J(V) simple Simmons$')
        plt.loglog(V_values, J_values3, label=f'$J(V) Simmons$')
        plt.xlabel('Bias Voltage $V$ (V)')
        plt.ylabel('Current Density $J$ (A/cm$^2$)')
        plt.title('Tunneling Current Density vs. Bias Voltage')
        plt.grid(True)
        plt.legend()
        plt.show()

    def plot_current_voltage_extended(self, V_min, V_max, num_points=20,
                                      models=('base', 'A', 'B', 'C')):
        """
        Extended plot showing all model curves.

        Models:
          'base' — WKB direct integration, no image charge (existing)
          'A'    — Direct integration with image charge
          'B'    — SCM without exchange-correlation
          'C'    — Full SCM with LDA exchange-correlation

        num_points defaults to 20 because Models B and C are computationally
        expensive (~30 s per voltage point).
        """
        V_values = np.geomspace(V_min, V_max, num_points)

        results = {m: [] for m in models}
        V_valid = {m: [] for m in models}

        dispatchers = {
            'base': self.total_current_density,
            'A':    self.current_density_image_charge,
            'B':    self.current_density_scm,
            'C':    self.current_density_scm_xc,
        }
        labels = {
            'base': r'WKB (no image charge)',
            'A':    r'Direct integration + image charge (Model A)',
            'B':    r'SCM no $V_{xc}$ (Model B)',
            'C':    r'Full SCM + $V_{xc}$ (Model C)',
        }
        colors = {'base': 'grey', 'A': 'blue', 'B': 'green', 'C': 'red'}
        linestyles = {'base': '--', 'A': '-.', 'B': '-', 'C': '-'}

        print(f"Computing {num_points} voltage points for models {models} ...")
        for i, V in enumerate(V_values):
            print(f"  V = {V:.4f} V  ({i + 1}/{num_points})")
            for m in models:
                try:
                    J = dispatchers[m](V)
                    if J > 0:
                        results[m].append(J)
                        V_valid[m].append(V)
                except Exception as exc:
                    print(f"    [{m}] failed at V={V:.4f} V: {exc}")

        plt.figure(figsize=(8, 6))
        for m in models:
            if V_valid[m]:
                plt.loglog(V_valid[m], results[m],
                           label=labels[m],
                           color=colors[m],
                           linestyle=linestyles[m])

        # Also overlay the Simmons analytical formulas for reference
        J_simmons = [self.Simmons(V) for V in V_values if self.Simmons(V) > 0]
        V_simmons = [V for V in V_values if self.Simmons(V) > 0]
        if V_simmons:
            plt.loglog(V_simmons, J_simmons,
                       label='Simmons (analytical)', color='black', linestyle=':')

        plt.xlabel('Bias Voltage $V_g$ (V)')
        plt.ylabel('Current Density $J$ (A/cm$^2$)')
        plt.title('Tunneling Current Density — All Models')
        plt.grid(True, which='both', alpha=0.4)
        plt.legend(fontsize=9)
        plt.tight_layout()
        plt.show()


if __name__ == "__main__":
    # Parameters for the metal-insulator-metal junction
    Ef = 5.5  # Fermi energy (eV)
    W = 5.1  # Work function (eV)
    d = 1  # Barrier thickness (nm)

    tunnel_junction = TunnelingCurrent(Ef=Ef, W=W, d=d)

    V_min = 0.01  # V
    V_max = 10.   # V

    # --- Quick comparison: all models (fewer points due to SCM computation cost) ---
    tunnel_junction.plot_current_voltage_extended(V_min, V_max, num_points=15,
                                                  models=('base', 'A', 'B', 'C'))

    # --- Dense base + Simmons only (fast) ---
    # tunnel_junction.plot_current_voltage(V_min, V_max, num_points=500)

# plt.figure()
#
# colors = ['r', 'g', 'b', 'c', 'm', 'y', 'k', 'w']
#
# x = np.linspace(0, e * (Ef + W), num_points)
# V = [0.01, 0.1, 1, 10]
#
# for i, v in enumerate(V):
#     y1 = []
#     y2 = []
#     tunnel_junction.set_bias_voltage(v)
#
#     for t in x:
#         y1.append(tunnel_junction.integrand_1(t))
#         y2.append(tunnel_junction.integrand_2(t))
#
#     # m = max(y1)
#     # y1 = y1 / m
#     # y2 = y2 / m
#
#     plt.plot(x, y1, color=colors[i], linestyle='-')
#     plt.plot(x, y2, color=colors[i], linestyle=':')
# plt.grid(True)
# plt.show()
