package scr;

import java.io.BufferedReader;
import java.io.FileReader;
import java.io.IOException;
import java.util.ArrayList;
import java.util.List;

public class NearestNeighbor2 {

    private final List<DrivingData> trainingData;

    public NearestNeighbor2() {
        this.trainingData = new ArrayList<>();
    }

    public void readPointsFromCSV(String filename) {
        try {
            BufferedReader reader = new BufferedReader(new FileReader(filename));
            String line;
            while ((line = reader.readLine()) != null) {
                if (line.startsWith("DistanzaLineaCentrale; SensoreSX3; SensoreSX2; SensoreSX1; SensoreCentrale; SensoreDX1; SensoreDX2; SensoreDX3; AngoloTraccia; Velocità; Classe")) {
                    continue; // Skip header
                }
                String[] parts = line.split(";");
                double trackPos = Double.parseDouble(parts[0].trim());
                double sensorSX1 = Double.parseDouble(parts[1].trim());
                double sensorSX2 = Double.parseDouble(parts[2].trim());
                double sensorSX3 = Double.parseDouble(parts[3].trim());
                double sensorC = Double.parseDouble(parts[4].trim());
                double sensorDX1 = Double.parseDouble(parts[5].trim());
                double sensorDX2 = Double.parseDouble(parts[6].trim());
                double sensorDX3 = Double.parseDouble(parts[7].trim());
                double angle = Double.parseDouble(parts[8].trim());
                double speed = Double.parseDouble(parts[9].trim());
                int cls = Integer.parseInt(parts[10].trim());
                trainingData.add(new DrivingData(trackPos, sensorSX1, sensorSX2, sensorSX3, sensorC, sensorDX1, sensorDX2, sensorDX3, angle, speed, cls));
            }
            reader.close();
        } catch (IOException e) {
            e.printStackTrace();
        }
    }

    public DrivingData findNearestNeighbor(DrivingData testPoint) {
        if (trainingData.isEmpty()) {
            return new DrivingData(0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0); // Nessun dato di allenamento disponibile, restituisci un punto vuoto
        }

        DrivingData nearestNeighbor = trainingData.get(0); // Imposta il primo punto come punto più vicino iniziale
        double minDistance = testPoint.distance(nearestNeighbor); // Calcola la distanza dal primo punto

        // Cerca il punto più vicino
        for (DrivingData point : trainingData) {
            double distance = testPoint.distance(point);
            
            if (distance < minDistance) {
                minDistance = distance;
                nearestNeighbor = point;
            }
        }

        return nearestNeighbor;
    }

    public List<DrivingData> getTrainingData() {
        return trainingData;
    }
}
