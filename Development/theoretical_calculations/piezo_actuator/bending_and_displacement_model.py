"""
Deflection of the circular axisymmetric unimorph piezo actuator (piezo disc on a metal backplate).

Reference:
    S. Dong, K. Uchino, L. Li, D. Viehland, "Analytical solutions for the transverse deflection of a piezoelectric
    circular axisymmetric unimorph actuator", IEEE Trans. Ultrason. Ferroelectr. Freq. Control 54(6), 1240-1249 (2007).
"""
import matplotlib.pyplot as plt
import numpy as np


class PiezoMovement:
    def __init__(
        self,
        radius=10e-3,         # bending radius (m); AB2072S: plate 20 mm, ceramic 15 mm diameter
        hp=0.23e-3,           # piezo thickness (m); AB2072S: 0.43 mm total - 0.20 mm plate
        hm=0.20e-3,           # backplate thickness (m)
        max_voltage=10,       # peak voltage magnitude; bipolar range is ±max_voltage (V)
        bits=16,              # DAC resolution; codes span the full bipolar range
        standoff_length=13.5e-3,  # tip apex below the disc (m): standoff plus tip
        Ym=193e9,             # backplate Young's modulus (Pa); AB2072S: stainless steel (brass would be 105e9)
        vm=-0.29,             # backplate Poisson's ratio, same sign convention as the piezo (brass -0.34)
        efficiency_factor=1.0 # 1 = free model; < 1 models the clamped, rotationally fixed rim (bends less)
    ):
        # Voltage / DAC config
        self.max_voltage = max_voltage          # peak voltage (V); full swing is -max_voltage to +max_voltage
        self.bipolar_range = 2 * max_voltage    # total voltage range (V)
        self.bits = bits
        self.lsb_voltage = self.bipolar_range / 2**self.bits  # voltage per DAC step

        # Geometry
        self.radius = radius
        self.standoff_length = standoff_length

        # Piezo Parameters
        self.hp = hp
        self.vp = -0.33   # Poisson's ratio
        self.Yp = 80e9    # Young's modulus (Pa)
        self.D = 150e-12  # transverse piezoelectric constant d31 (m/V)

        # Backplate Parameters
        self.hm = hm
        self.vm = vm      # Poisson's ratio
        self.Ym = Ym      # Young's modulus (Pa)

        self.Ez = 0  # electric field (V/m)

        self.efficiency_factor = efficiency_factor

        # Derived composite beam constants
        Y1 = self.Yp / (1 - self.vp**2)
        Y2 = self.Ym / (1 - self.vm**2)

        tn2 = (Y2 * self.hm**2 + Y1 * self.hp**2 + 2 * Y1 * self.hp * self.hm) / (2 * (Y2 * self.hm + Y1 * self.hp))
        tn1 = (self.hp + self.hm) - tn2

        beta_m = (1 / 3 * self.Ym * ((self.hm - tn2)**3 + tn2**3)) / (1 - self.vm**2)
        beta_p = (1 / 3 * self.Yp * (tn1**3 - (self.hm - tn2)**3)) / (1 - self.vp**2)

        self.e = self.D * self.Yp / (1 - self.vp)
        self.alpha_p = 1 / 2 * self.hp * (self.hp + 2 * self.hm - 2 * tn2)

        self.v = (self.vp * beta_p + self.vm * beta_m) / (beta_p + beta_m)
        self.D_comp = beta_p + beta_m

    def apply_voltage(self, V):
        self.Ez = V / self.hp

    def deflection(self, r):
        return self.efficiency_factor * self.alpha_p * self.e * self.Ez / (2 * (1 + self.v) * self.D_comp) * (self.radius**2 - r**2)

    def center_deflection(self):
        return self.efficiency_factor * self.radius**2 * self.alpha_p * self.e * self.Ez / (2 * (1 + self.v) * self.D_comp)

    def tilt_angle(self):
        return np.arctan(-self.efficiency_factor * self.radius * self.alpha_p * self.e * self.Ez / (2 * (1 + self.v) * self.D_comp))

    def lateral_deflection(self):
        alpha = np.abs(self.tilt_angle())
        x = np.sin(alpha) * self.standoff_length
        error_z = self.standoff_length * (1 - np.cos(alpha))
        return x, error_z

    def plot_performance(self):
        V_values = np.linspace(0, self.max_voltage, 200)

        z, x, error_z = [], [], []
        for V in V_values:
            self.apply_voltage(V)
            z.append(self.center_deflection() * 1e9)
            u, v = self.lateral_deflection()
            x.append(u * 1e9)
            error_z.append(v * 1e9)

        # Mirror to full bipolar range
        V_full = np.concatenate([-V_values[::-1], V_values])
        z_full = np.concatenate([-np.array(z[::-1]), z])
        x_full = np.concatenate([-np.array(x[::-1]), x])
        error_z_full = np.concatenate([np.array(error_z[::-1]), error_z])

        fig, axes = plt.subplots(1, 2, figsize=(12, 5))
        fig.suptitle(
            f"Piezo Performance  (r={self.radius*1e3:.1f} mm, "
            f"hp={self.hp*1e3:.2f} mm, hm={self.hm*1e3:.2f} mm)",
            fontsize=13
        )

        # Left: Z and X deflection
        axes[0].plot(V_full, z_full, label="Z-Axis deflection")
        axes[0].plot(V_full, x_full, label="X-Axis deflection")
        axes[0].set_title("Deflection vs. Voltage")
        axes[0].set_xlabel("Voltage (V)")
        axes[0].set_ylabel("Deflection (nm)")
        axes[0].grid(True, linestyle="--", alpha=0.7)
        axes[0].legend()

        # Right: Z error from X tilt
        axes[1].plot(V_full, error_z_full, color="tab:red", label="Z error from X tilt")
        axes[1].set_title("Z Error due to X-Axis Tilt vs. Voltage")
        axes[1].set_xlabel("Voltage (V)")
        axes[1].set_ylabel("Z Error (nm)")
        axes[1].grid(True, linestyle="--", alpha=0.7)
        axes[1].legend()

        plt.tight_layout()
        plt.show()

        # Restore Ez to zero after plotting
        self.Ez = 0

    def print_performance(self):
        # --- Total bipolar range (-max_voltage to +max_voltage) ---
        # Deflection at +max_voltage equals the deflection at -max_voltage by symmetry,
        # so total swing is 2 × deflection(max_voltage).
        self.apply_voltage(self.max_voltage)
        z_peak = self.center_deflection()
        x_peak, error_z_peak = self.lateral_deflection()

        print(f"Bipolar voltage range: ±{self.max_voltage} V  ({self.bipolar_range} V total)")
        print(f"DAC resolution:        {self.bits} bits  →  LSB = {self.lsb_voltage * 1e3:.4f} mV")
        print()
        print(f"Z-Axis range (bipolar): {int(2 * z_peak * 1e9)} nm")
        print(f"X-Axis range (bipolar): {int(2 * x_peak * 1e9)} nm,  Z error from X tilt: {int(error_z_peak * 1e12)} pm")
        print()

        # --- LSB: one DAC step = lsb_voltage ---
        self.apply_voltage(self.lsb_voltage)
        print(f"Z-Axis LSB: {int(self.center_deflection() * 1e12)} pm")
        print(f"X-Axis LSB: {int(self.lateral_deflection()[0] * 1e12)} pm")

    def per_volt(self):
        """Small-signal constants (m/V): centre deflection in Z and lateral tip motion per volt."""
        self.apply_voltage(1.0)
        z = self.center_deflection()
        x = self.lateral_deflection()[0]
        self.Ez = 0
        return z, x


LATERAL_MEASURED = 78e-9  # m/V, mean of X 71.9 and Y 84.0 nm/V from the HOPG lattice

if __name__ == "__main__":
    # Disc in the scan head: PUI Audio AB2072S. The model has one radius for plate and ceramic, so 10 mm (plate)
    # and 7.5 mm (ceramic) bracket the real disc. The free model is an upper bound: the clamped rim bends less.
    print("AB2072S, free model (efficiency factor 1), small-signal constants")
    for r in (10e-3, 9e-3, 7.5e-3):
        z, x = PiezoMovement(radius=r).per_volt()
        f = LATERAL_MEASURED / x
        print(f"  r = {r*1e3:4.1f} mm:  Z {z*1e9:5.0f} nm/V, lateral {x*1e9:5.0f} nm/V,  "
              f"factor fitted to the lattice {f:.2f},  Z from the ratio {z/x*LATERAL_MEASURED*1e9:3.0f} nm/V")

    print()
    print("=== AB2072S, plate radius, efficiency factor 1 ===")
    piezo = PiezoMovement()
    piezo.print_performance()
    piezo.plot_performance()
