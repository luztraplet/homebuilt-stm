"""
Tunneling current density with the Simmons formulas.

Reference:
    J. G. Simmons, "Generalized formula for the electric tunnel effect between similar electrodes separated by a thin
    insulating film", J. Appl. Phys. 34, 1793 (1963), doi:10.1063/1.1702682.
"""
import matplotlib.pyplot as plt
import numpy as np
from scipy.constants import e, hbar, m_e, k, pi, c
from scipy.integrate import quad


class TunnelingCurrent:
    def __init__(self, W, d):
        self.W = W # Work function (eV)
        self.d = d * 10 # Barrier thickness (Ang.)
        self.T = 300 # Temperature (K)
        self.R = 10 * 1e-9 # Tip Radius (m)
        self.V = 0.0 # Bias voltage (V)

        self.kappa = np.sqrt(2 * m_e * self.W * e) / hbar # works with J and not eV

    def simple_simmons(self):
        x1 = 6 / (2 * self.W)
        x2 = self.d - x1
        delta_x = x2 - x1
        phi_l = self.W - (5.75 / (2 * delta_x)) * np.log(x2 * (self.d - x1) / (x1 * (self.d - x2)))

        return 1e4 * 3.16 * 1e10 / delta_x * np.sqrt(phi_l) * self.V * np.exp(-1.025 * delta_x * np.sqrt(phi_l)) * (
                    1 + 3e-9 * delta_x ** 2 * 300 ** 2 / phi_l)

    def full_simmons(self):
        x1 = 3 / self.W
        if self.V <= self.W:
            x2 = self.d * (1 - 46 / (6 * self.W * self.d + 20 - 4 * self.V * self.d)) + x1
        else:
            x2 = (self.W * self.d - 14) / self.V
        delta_x = x2 - x1
        phi_l = self.W - (self.V / (2 * self.d)) * (x1 + x2) - (5.75 / (2 * delta_x)) * np.log(x2 * (self.d - x1) / (x1 * (self.d - x2)))

        return 1e4 * (6.2 * 1e10 / delta_x ** 2) * (phi_l * np.exp(-1.025 * delta_x * np.sqrt(phi_l)) - (phi_l + self.V) * np.exp(
            -1.025 * delta_x * np.sqrt(phi_l + self.V))) * (1 + 3e-9 * delta_x ** 2 * 300 ** 2 / phi_l)

    def effective_area(self):
        return pi * self.R / self.kappa * (1 - np.exp(-self.kappa * self.R))

    def effective_lateral_resolution(self):
        return np.sqrt(self.effective_area()/pi)


    def plot_voltage(self, V_min, V_max, num_points=100):
        V_values = np.geomspace(V_min, V_max, num_points)
        J_simple = np.array([])
        J_full = np.array([])

        # Calculate current density for each voltage
        for V in V_values:
            self.V = V
            J_simple = np.append(J_simple, self.simple_simmons())
            J_full = np.append(J_full, self.full_simmons())

        Current = J_full * self.effective_area()

        print(f"Calculated effective area for given Radius ({round(self.R * 1e9, 3)} nm): {round(self.effective_area()*1e18, 4)} nm^2")
        print(f"Results in lateral resolution: {round(self.effective_lateral_resolution()*1e9, 4)} nm")

        # Plotting
        fig, (ax1, ax2) = plt.subplots(2, 1, sharex=True, figsize=(8, 8))
        ax1.loglog(V_values, J_simple, label=f'Simple Simmons', color='blue')
        ax1.loglog(V_values, J_full, label=f'Full Simmons', color='red')
        ax1.set_ylabel('Current Density $J$ (A/m$^2$)')
        ax1.set_title('Tunneling Characteristics vs. Bias Voltage')
        ax1.grid()
        ax1.legend()


        ax2.loglog(V_values, Current, label=f'$I(A)$ Total Current', color='green')
        ax2.set_xlabel('Bias Voltage $V$ (V)')
        ax2.set_ylabel('Total Current $I(A)$', color='green')
        ax2.tick_params(axis='y', labelcolor='green')
        ax2.grid()
        ax2.legend()

        fig.tight_layout()
        plt.show()

    def plot_gap(self, d_min, d_max, num_points=100):
        d_values = np.geomspace(d_min, d_max, num_points)
        J_simple = np.array([])
        J_full = np.array([])

        # Calculate current density for each voltage
        for d in d_values:
            self.d = d * 10  # nm -> Angstrom, same conversion as __init__
            J_simple = np.append(J_simple, self.simple_simmons())
            J_full = np.append(J_full, self.full_simmons())

        Current = J_full * self.effective_area()

        print(f"Calculated effective area for given Radius ({round(self.R * 1e9, 3)} nm): {round(self.effective_area()*1e18, 4)} nm^2")
        print(f"Results in lateral resolution: {round(self.effective_lateral_resolution()*1e9, 4)} nm")

        # Plotting
        fig, (ax1, ax2) = plt.subplots(2, 1, sharex=True, figsize=(8, 8))
        ax1.loglog(d_values, J_simple, label=f'Simple Simmons', color='blue')
        ax1.loglog(d_values, J_full, label=f'Full Simmons', color='red')
        ax1.set_ylabel('Current Density $J$ (A/m$^2$)')
        ax1.set_title('Tunneling Characteristics vs. Gap Distance')
        ax1.grid()
        ax1.legend()


        ax2.loglog(d_values, Current, label=f'$I(A)$ Total Current', color='green')
        ax2.set_xlabel('Gap Distance $d$ (nm)')
        ax2.set_ylabel('Total Current $I(A)$', color='green')
        ax2.tick_params(axis='y', labelcolor='green')
        ax2.grid()
        ax2.legend()

        fig.tight_layout()
        plt.show()




if __name__ == "__main__":
    W = 5.1  # Work function (eV)
    d = 0.5  # Barrier thickness (nm)

    tunnel_junction = TunnelingCurrent(W=W, d=d)

    tunnel_junction.plot_voltage(0.001, 5)

    # tunnel_junction.V = 50
    # tunnel_junction.plot_gap(1, 10)
