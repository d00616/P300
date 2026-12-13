# Archiv: Board V4.0 (11/2026)

Fertigungsdaten der ersten gebauten Fassung, damit vorhandene Leiterplatten V4.0 noch bestückt werden können (z. B.
eine Schablone aus der Pastenlage `p300-mainboard/gerber/p300-mainboard-F_Paste.gtp` bzw. aus dem Gerber-ZIP).

- Gerber und Bohrdaten sind identisch mit der Bestellung vom 15.11.2026; Stücklisten und
  Bestückungsdateien enthalten die Korrekturen bis 11.12.2026 (C1 bestückt, SCD41 selbst nachrüsten, Drehungen).
- Panel 142,7 × 132,8 mm (Mainboard mit den vier Sensorknoten, Kantenschienen links und rechts). Die Schablone von
  V4.1 passt nicht: anderes Panel, andere Sensorknoten.
- Bekannte Fehler und ihre Umgehung: siehe „Known issues (board V4)“ in [../../README.md](../../README.md)
  (J9 gespiegelt, Bypass schließt nicht, Löcher des SDP810-Trägers).
- KiCad-Projekte von V4.0 liegen in den Board-Ordnern (Schaltplan, Layout, Projekt). Sie nutzen die Footprints und
  3D-Modelle aus `hardware/footprints` und `hardware/3dmodels` (seit V4.0 unverändert). Die Kupferlagen daraus stimmen
  mit den Gerbern der Bestellung überein. Der Generator in diesem Stand liegt unter `generator/` (nur zum Nachlesen,
  er erzeugt in die Ordner unter `hardware/`).
