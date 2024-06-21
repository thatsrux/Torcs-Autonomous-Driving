package scr;

import java.io.BufferedReader;
import java.io.FileReader;
import java.io.IOException;
import java.util.ArrayList;
import java.util.List;

public class NearestNeighbor {

    private final List<DrivingData> trainingData;
    private KDTree kdtree;
    private final int[] classCounts; // VERIFICA NEI COSTRUTTORI CHE QUESTO SIA CONFORME CON QUELLO CHE STAI IPOTIZZANDO!
    private final String firstLineOfTheFile; // VERIFICA  NEI COSTRUTTORI CHE QUESTO SIA CONFORME CON QUELLO CHE STAI IPOTIZZANDO!

    public NearestNeighbor(String filename) {
        this.trainingData = new ArrayList<>();
        this.kdtree = null;
        this.classCounts = new int[10]; // Assuming classes are labeled 0-9
        this.firstLineOfTheFile = "DistanzaLineaCentrale; SensoreSX3; SensoreSX2; SensoreSX1; SensoreCentrale; SensoreDX1; SensoreDX2; SensoreDX3; AngoloTraccia; Velocità; Classe";
        this.readPointsFromCSV(filename);
    }

    private void readPointsFromCSV(String filename) {
        try {
            BufferedReader reader = new BufferedReader(new FileReader(filename));
            String line;
            while ((line = reader.readLine()) != null) {
                if (line.startsWith(firstLineOfTheFile)) {
                    continue; // Skip header
                }
                // Aggiungo il campione richiamando il costruttore che prende come input la stringa letta
                trainingData.add(new DrivingData(line));
            }
            reader.close();
        } catch (IOException e) {}
        this.kdtree = new KDTree(trainingData); // Inizializza il KDTree utilizzando i punti letti
    }

    public List<DrivingData> findKNearestNeighbors(DrivingData testPoint, int k) {
        return kdtree.kNearestNeighbors(testPoint, k);
    }

    public int classify(DrivingData testPoint, int k) {
        List<DrivingData> kNearestNeighbors = findKNearestNeighbors(testPoint, k);

        // Count the occurrences of each class in the k nearest neighbors
        for (DrivingData neighbor : kNearestNeighbors) {
            classCounts[neighbor.cls]++;
        }

        // Find the class with the maximum count
        int maxCount = -1;
        int predictedClass = -1;
        for (int i = 0; i < classCounts.length; i++) {
            if (classCounts[i] > maxCount) {
                maxCount = classCounts[i];
                predictedClass = i;
            }
        }

        return predictedClass;
    }

    public List<DrivingData> getTrainingData() {
        return trainingData;
    }

}


