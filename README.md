# TORCS Autonomous Driving

Questo progetto implementa un client in Java per **TORCS (The Open Racing Car Simulator)**, progettato per lo sviluppo e il test di agenti di guida autonoma. Il sistema è in grado di raccogliere dati di guida tramite input umano e di utilizzare algoritmi di machine learning per guidare autonomamente il veicolo riproducendo il comportamento appreso.

## 🚀 Tecnologie e Architettura

Il progetto è sviluppato interamente in **Java** ed è strutturato per interfacciarsi con il server di gara di TORCS tramite un'architettura client-server basata su **socket UDP**. 

### 📡 Comunicazione e Sensori
- **Client UDP (`Client.java`, `SocketHandler.java`)**: Gestisce la connessione con il server TORCS, rispettando i vincoli di tempo per l'invio e la ricezione dei pacchetti.
- **Parsing dei Sensori (`MessageBasedSensorModel.java`, `MessageParser.java`)**: Il server invia stringhe contenenti lo stato del veicolo. Il client analizza questi messaggi per estrarre informazioni cruciali come la velocità, l'angolo rispetto all'asse della pista, la posizione sulla carreggiata, l'RPM del motore e le distanze rilevate dai telemetri (track edge sensors).
- **Attuazione (`Action.java`)**: I comandi generati dal controller (acceleratore, freno, sterzo, marcia e frizione) vengono incapsulati in un'azione e inviati al server per controllare il veicolo.

## 🧠 Implementazioni e Modelli di Guida

Il cuore del progetto è il `SimpleDriver.java`, che gestisce la logica di controllo del veicolo attraverso diverse modalità operative:

### 1. Acquisizione Dati e Addestramento (Training Mode)
In questa modalità (`training = true`), un operatore umano guida il veicolo utilizzando la tastiera. 
Ad ogni step di simulazione, il sistema:
- Legge i valori dei sensori della vettura.
- Mappa l'input da tastiera (e la logica di base) a una delle **10 classi di azione** predefinite (es. accelerazione leggera, sterzata a sinistra, frenata, retromarcia, ecc.).
- **Normalizza** i dati dei sensori (utilizzando la normalizzazione Min-Max) per garantire che tutte le feature abbiano la stessa scala di grandezza.
- Salva lo stato vettoriale e l'azione in un file CSV (`dataset.csv`). Questo processo crea il dataset esperienziale per il Behavioral Cloning.

### 2. Guida Autonoma (AutoDrive Mode)
Una volta generato il dataset, l'agente può guidare in modo completamente autonomo (`autoDrive = true`). Il sistema utilizza un approccio di Machine Learning Supervisionato basato sull'algoritmo **K-Nearest Neighbors (KNN)**:
- **Nearest Neighbor (`NearestNeighbor.java`)**: Cerca linearmente nel dataset lo stato (vettore di feature dei sensori) più simile allo stato corrente, applicando la metrica della distanza euclidea (`DrivingData.java`). Una volta trovato il "vicino più prossimo", l'agente esegue la classe di azione associata a quel dato storico.
- **Ottimizzazione con KD-Tree (`KDTree.java`)**: Per rendere la ricerca dei punti più vicini molto più efficiente dal punto di vista computazionale (passando da una complessità lineare a una logaritmica media), il progetto implementa anche un **K-Dimensional Tree**. Questa struttura ad albero suddivide ricorsivamente lo spazio multidimensionale delle feature, permettendo all'algoritmo di scartare grandi porzioni di dati irrilevanti durante la ricerca dello stato più simile.

### 3. Logiche di Controllo Ausiliarie
Oltre all'agente di machine learning, il controller integra dei filtri e delle routine di basso livello per migliorare la stabilità del veicolo:
- **ABS (Anti-lock Braking System)**: Un algoritmo che calcola lo scorrimento delle ruote (slip) confrontando la velocità della vettura con la velocità di rotazione delle singole ruote, andando a mitigare la forza frenante per prevenire il blocco.
- **Gestione del Cambio e Frizione**: Cambio automatico basato sui giri del motore (RPM) per salire o scendere di marcia al momento ottimale, integrato con una gestione dinamica della frizione in fase di partenza per massimizzare l'accelerazione iniziale senza far spegnere il motore.

## ⚙️ Esecuzione del Progetto

1. **Avvio del Server TORCS**: È necessario avviare una gara in TORCS selezionando un bot di rete (come `scr_server`) in attesa di connessione sulla porta configurata.
2. **Esecuzione del Client Java**: Avviando il file principale (`Client.java`), si possono passare come argomenti i parametri di connessione e le logiche operative (`training:true` o `autoDrive:true`) per definire la modalità di funzionamento.
3. **Flusso di Esecuzione**: Il client si autentica con il server, calcola gli angoli di inizializzazione per i sensori telemetrici e inizia un ciclo continuo di *Sense-Plan-Act* a bassa latenza, che prosegue fino al termine della gara o allo spegnimento del server.
