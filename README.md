Empirischer Vergleich: Physik-informierter Pure-Pursuit-Regler vs. PPO-Agent am fahrphysikalischen Grenzbereich

Dieses Repository enthält den Quellcode, die Trainingskonfiguration sowie die trainierten neuronalen Netze zur Bachelorarbeit im Studiengang Angewandte Informatik (B.Sc.) an der Hochschule Ravensburg-Weingarten (RWU).
Lizenzhinweis zu Vehicle Physics Pro (VPP):
Aus lizenzrechtlichen Gründen sind die kommerziellen Dateien, DLLs und Assets des Vehicle Physics Pro (VPP) SDKs von Edy's Projects nicht in diesem Repository enthalten. Enthalten sind ausschließlich die eigenentwickelten C#-Skripte, die ML-Agents-Konfiguration sowie die trainierten ONNX-Modelle.

Projektübersicht

In dieser Arbeit werden zwei Steuerungsansätze für autonome Fahrzeugführung in einer 3D-Mehrkörper-Simulationsumgebung (Unity + VPP) bei niedriger Regelfrequenz (10 Hz), deaktivierten Fahrassistenzsystemen (ABS, ASR, ESP) und ohne direkte Kenntnis des Straßenreibwerts μ verglichen:
1. Physik-informierter Pure-Pursuit-Regler (PurePursuit.cs): Geometrische Querregelung mit geschwindigkeitsabhängiger Vorausschau (\(L_{f}\)), erweitert um eine vorausschauende Bremsweg-Kurvenanalyse sowie eine Längs-/Querkraftkopplung nach dem Kamm'schen Kreis.
2. Deep-Reinforcement-Learning-Agent (PPOController.cs): Modellfreies neuronales Netz (3 × 256 MLP), trainiert mit Unity ML-Agents über ein dreistufiges prozedurales Curriculum mit variierenden Reibwerten (\(\mu \in [0{,}25;\,0{,}95]\)) über drei unabhängige Zufalls-Seeds (Seed1.onnx–Seed3.onnx).
Getestet wird im Zero-Shot-Verfahren auf drei um den Faktor 10 skalierten Strecken aus dem f1tenth_racetracks-Repository (Spielberg, Catalunya, Austin) über vier Haftungsstufen (\(\mu \in \{0{,}95;\,0{,}80;\,0{,}65;\,0{,}50\}\)).

Repository-Struktur


Scripts/ (Unity C#-Skripte)

• IVehicleInput.cs – Gemeinsame Steuerungs-Schnittstelle (Lenkung, Gas, Bremse)
• VehicleInterfaceBridge.cs – Einheitliche 10-Hz-Regelschnittstelle zu VPP inkl. automatischem Anlasser
• VehicleUtils.cs – Hilfsfunktionen für Fahrzeugkinematik und Sensordaten
• PurePursuit.cs – Physik-informierter Pure-Pursuit-Regler (Vorausschau, Bremsweg & Kamm'scher Kreis)
• PPOController.cs – ML-Agents-Integration, 33D-Beobachtungsraum & Gauß-Reward-Funktion
• PathTracker.cs – Spline-Auswertung, Querabweichung (CTE) & Krümmungsabtastung entlang des Horizonts
• TrackImporter.cs – Import und 1:10-Skalierung der F1TENTH-CSV-Streckendaten
• TrackGenerator.cs – Prozedurale Rundkurs-Generierung & dreistufiges Curriculum
• MyCustomGripManager.cs – Dynamische Anpassung des Straßenreibwerts (μ)
• CrashRecovery.cs – Abflug- und Dreher-Erkennung sowie erschütterungsfreies Zurücksetzen
• SimulationManager.cs – Verwaltung von Trainings- und Evaluationsmodus
• PPTuningRunner.cs – Automatisierte Rastersuche zur Kalibrierung von Pure Pursuit auf Silverstone
• BenchmarkRunner.cs – Automatisierte Testläufe über Referenzstrecken und Haftungsstufen
• TelemetryExporter.cs – Aufzeichnung der Metriken (Rundenzeit, CTE, IAE/ISE, Haftauslastung) unter Ausklammerung der Erholungsphasen

Training/ (ML-Agents Konfiguration & Modelle)

• ppo_path.yaml – Hyperparameter- und Netzwerk-Konfiguration für Unity ML-Agents
• Seed1.onnx, Seed2.onnx, Seed3.onnx – Trainierte PPO-Policies nach jeweils 5,0 ⋅ 10⁶ Schritten

Voraussetzungen & Einrichtung

• Unity Editor: 6000.3.10f1 (Unity 6)
• Vehicle Physics Pro (VPP): Community Edition / SDK (vehiclephysics.com) – muss separat bezogen und in das Unity-Projekt importiert werden
• Unity ML-Agents: Python-Paket mlagents 1.1.0 (com.unity.ml-agents v3.0.0)

Kurzanleitung zur Inbetriebnahme

1. Unity-Projekt (6000.3.10f1) mit installiertem Vehicle Physics Pro (VPP) und Unity ML-Agents öffnen.
2. Die Dateien aus Scripts/ in den Assets/Scripts/-Ordner des Projekts kopieren.
3. Das Versuchsfahrzeug (1:1 Pickup mit deaktiviertem ABS/ASR/ESP) mit VehicleInterfaceBridge, PathTracker, CrashRecovery sowie wahlweise PurePursuit oder PPOController (Behavior Parameters: Space Size = 33, Continuous Actions = 2, Modell = Seed1.onnx–Seed3.onnx) verknüpfen.
4. Für eigenes Training mlagents-learn Training/ppo_path.yaml --run-id=ppo_run --num-envs=5 starten.

Autor

• Niclas Schweizer – Hochschule Ravensburg-Weingarten (B.Sc. Angewandte Informatik, 2026)