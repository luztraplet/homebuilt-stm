# Low-cost STM with atomic resolution

A home-built scanning tunneling microscope that resolves the atomic lattice of graphite in air, for about 600 CHF.
Designed and built from scratch as a semester project at ETH Zurich: mechanics, electronics, firmware and software.

![The scan head, graphite terraces and the atomic lattice of graphite](.github/images/banner.jpg)

*Left: the scan head with two of its circuit boards (photo: Leo Burkart). Middle: atomic steps on a graphite surface. Right: the atomic lattice of graphite (filtered).*

## Report

**[Read the full report (PDF)](Report/latex/main.pdf)**

The report is the best place to start. It explains how the microscope works, how it was built and why, how well it
performs, and what we would do differently.

## Repository

| Folder | Content |
|---|---|
| [Mechanics](Mechanics/README.md) | CAD files of the scan head and the vibration isolation |
| [Electronics](Electronics/README.md) | Schematics, PCBs and Gerber files |
| [Firmware](Firmware/README.md) | Feedback loop, approach and scan on a Teensy 4.0 |
| [Software](Software/README.md) | Control window, live plots and a simulator |
| [Report](Report/README.md) | Report, figures and the measurements behind them |
| [Development](Development/README.md) | Calculations, test sketches and characterisation |
| [Parts list](PARTS_LIST.md) | Everything besides the board components |

If you want to build your own, read the report first and then the README in each folder.

## Credits

By Luzian Trapletti and Ruben Leuzinger. Inspired by the home-built microscopes of
[John Alexander](https://john-alexander42.github.io/simple-stm-web-page/Project.htm),
[Dan Berard](https://dberard.com) and [Jürgen Müller](https://www.e-basteln.de).

Code is licensed under MIT, hardware under CERN-OHL-P-2.0, documentation under CC BY 4.0 ([details](LICENSE.md)).
