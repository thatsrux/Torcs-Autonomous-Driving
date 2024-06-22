package scr;

import java.io.BufferedReader;
import java.io.BufferedWriter;
import java.io.File;
import java.io.FileReader;
import java.io.FileWriter;
import java.io.IOException;
import javax.swing.SwingUtilities;
import java.util.*;

public final class SimpleDriver extends Controller {

    public Action action;
    public char ch;
    private File f;
    //private NearestNeighbor knn;
    private NearestNeighbor2 nn;
    private String prototypes_filename;
    private boolean auto;
    private boolean addestramento;
    private boolean guidaAutonoma;

    /* Gear Changing Constants */
    final int[] gearUp = {8000, 8500, 9000, 9500, 10000, 0};
    final int[] gearDown = {0, 2500, 3000, 3000, 3500, 3500};

    /* Stuck constants */
    final int stuckTime = 25;
    final double stuckAngle = (double) 0.523598775; // PI/6

    /* Accel and Brake Constants */
    final double maxSpeedDist = 70;
    final double maxSpeed = 150;
    final double sin5 = (double) 0.08716;
    final double cos5 = (double) 0.99619;

    /* Steering constants */
    final double steerLock = (double) 0.785398;
    final double steerSensitivityOffset = (double) 100.0;
    final double wheelSensitivityCoeff = 1.5;

    /* ABS Filter Constants */
    final double wheelRadius[] = {(double) 0.3179, (double) 0.3179, (double) 0.3276, (double) 0.3276};
    final double absSlip = (double) 1.5;
    final double absRange = (double) 2.5;
    final double absMinSpeed = (double) 5.0;

    /* Clutching Constants */
    final double clutchMax = (double) 0.4;
    final double clutchDelta = (double) 0.04;
    final double clutchRange = (double) 0.85;
    final double clutchDeltaTime = (double) 0.02;
    final double clutchDeltaRaced = 10;
    final double clutchDec = (double) 0.01;
    final double clutchMaxModifier = (double) 1.3;
    final double clutchMaxTime = (double) 1.5;

    private int stuck = 0;

    // current clutch
    private double clutch = 0;
    private List<Double> trackPosList = new ArrayList<>();
    private List<Double> sensorSX1List = new ArrayList<>();
    private List<Double> sensorSX2List = new ArrayList<>();
    private List<Double> sensorSX3List = new ArrayList<>();
    private List<Double> sensorCList = new ArrayList<>();
    private List<Double> sensorDX1List = new ArrayList<>();
    private List<Double> sensorDX2List = new ArrayList<>();
    private List<Double> sensorDX3List = new ArrayList<>();
    private List<Double> angleList = new ArrayList<>();
    private List<Double> speedList = new ArrayList<>();
    private List<Integer> classList = new ArrayList<>();

    private double trackPosMean;
    private double sensorSX1Mean;
    private double sensorSX2Mean;
    private double sensorSX3Mean;
    private double sensorCMean;
    private double sensorDX1Mean;
    private double sensorDX2Mean;
    private double sensorDX3Mean;
    private double angleMean;
    private double speedMean;

    private double trackPosSTD;
    private double sensorSX1STD;
    private double sensorSX2STD;
    private double sensorSX3STD;
    private double sensorCSTD;
    private double sensorDX1STD;
    private double sensorDX2STD;
    private double sensorDX3STD;
    private double angleSTD;
    private double speedSTD;

    public SimpleDriver(boolean auto, boolean addestramento, boolean guidaAutonoma) {
        action = new Action();
        this.auto = auto;
        this.addestramento = addestramento;
        this.guidaAutonoma = guidaAutonoma;

        if (addestramento) {
            this.f = new File("dataset.csv");
            try (BufferedWriter bw = new BufferedWriter(new FileWriter(f))) {
                bw.append("DistanzaLineaCentrale; SensoreSX3; SensoreSX2; SensoreSX1; SensoreCentrale; SensoreDX1; SensoreDX2; SensoreDX3; AngoloTraccia; Velocità; Classe\n");
            } catch (IOException ex) {
            }
            keyboardCarControl();
            SwingUtilities.invokeLater(() -> new CharReader(this));
        }

        if (guidaAutonoma) {
            prototypes_filename = "dataset.csv";
            //knn = new NearestNeighbor(prototypes_filename);
            nn = new NearestNeighbor2();
            nn.readPointsFromCSV(prototypes_filename);
        }
    }

    @Override
    public void reset() {
        System.out.println("Restarting the race!");
    }

    @Override
    public void shutdown() {
        System.out.println("Bye bye!");
    }

    public int getGear(SensorModel sensors) {
        int gear = sensors.getGear();
        double rpm = sensors.getRPM();

        // if gear is 0 (N) or -1 (R) just return 1
        if (gear < 1) {
            return 1;
        }
        // check if the RPM value of car is greater than the one suggested
        // to shift up the gear from the current one
        if (gear < 6 && rpm >= gearUp[gear - 1]) {
            return gear + 1;
        } else // check if the RPM value of car is lower than the one suggested
        // to shift down the gear from the current one
        if (gear > 1 && rpm <= gearDown[gear - 1]) {
            return gear - 1;
        } else // otherwhise keep current gear
        {
            return gear;
        }
    }

    public double getSteer(SensorModel sensors) {
        // steering angle is compute by correcting the actual car angle w.r.t. to track
        // axis [sensors.getAngle()] and to adjust car position w.r.t to middle of track
        // [sensors.getTrackPos()*0.5]
        double targetAngle = (double) (sensors.getAngleToTrackAxis() - sensors.getTrackPosition() * 0.5);
        // at high speed reduce the steering command to avoid loosing the control
        if (sensors.getSpeed() > steerSensitivityOffset) {
            return (double) (targetAngle
                    / (steerLock * (sensors.getSpeed() - steerSensitivityOffset) * wheelSensitivityCoeff));
        } else {
            return (targetAngle) / steerLock;
        }
    }

    public double getAccel(SensorModel sensors) {

        // checks if car is out of track
        if (sensors.getTrackPosition() < 1 && sensors.getTrackPosition() > -1) {
            // reading of sensor at +5 degree w.r.t. car axis
            double rxSensor = (double) sensors.getTrackEdgeSensors()[10];
            // reading of sensor parallel to car axis
            double sensorsensor = (double) sensors.getTrackEdgeSensors()[9];
            // reading of sensor at -5 degree w.r.t. car axis
            double sxSensor = (double) sensors.getTrackEdgeSensors()[8];

            double targetSpeed;

            // track is straight and enough far from a turn so goes to max speed
            if (sensorsensor > maxSpeedDist || (sensorsensor >= rxSensor && sensorsensor >= sxSensor)) {
                targetSpeed = maxSpeed;
            } else {
                // approaching a turn on right
                if (rxSensor > sxSensor) {
                    // computing approximately the "angle" of turn
                    double h = sensorsensor * sin5;
                    double b = rxSensor - sensorsensor * cos5;
                    double sinAngle = b * b / (h * h + b * b);
                    // estimate the target speed depending on turn and on how close it is
                    targetSpeed = maxSpeed * (sensorsensor * sinAngle / maxSpeedDist);
                } // approaching a turn on left
                else {
                    // computing approximately the "angle" of turn
                    double h = sensorsensor * sin5;
                    double b = sxSensor - sensorsensor * cos5;
                    double sinAngle = b * b / (h * h + b * b);
                    // estimate the target speed depending on turn and on how close it is
                    targetSpeed = maxSpeed * (sensorsensor * sinAngle / maxSpeedDist);
                }

            }

            // accel/brake command is exponentially scaled w.r.t. the difference between
            // target speed and current one
            return (double) (2 / (1 + Math.exp(sensors.getSpeed() - targetSpeed)) - 1);
        } else {
            return (double) 0.3; // when out of track returns a moderate acceleration command
        }
    }

    @Override
    public Action control(SensorModel sensors) {

        if (auto) {
            // check if car is currently stuck
            if (Math.abs(sensors.getAngleToTrackAxis()) > stuckAngle) {
                // update stuck counter
                stuck++;
            } else {
                // if not stuck reset stuck counter
                stuck = 0;
            }

            // after car is stuck for a while apply recovering policy
            if (stuck > stuckTime) {
                /*
			 * set gear and sterring command assuming car is pointing in a direction out of
			 * track
                 */

                // to bring car parallel to track axis
                double steer = (double) (-sensors.getAngleToTrackAxis() / steerLock);
                int gear = -1; // gear R

                // if car is pointing in the correct direction revert gear and steer
                if (sensors.getAngleToTrackAxis() * sensors.getTrackPosition() > 0) {
                    gear = 1;
                    steer = -steer;
                }
                clutch = clutching(sensors, clutch);
                // build a CarControl variable and return it

                action.gear = gear;
                action.steering = steer;
                action.accelerate = 1.0;
                action.brake = 0;
                action.clutch = clutch;

            } else // car is not stuck
            {
                // compute accel/brake command
                double accel_and_brake = getAccel(sensors);
                // compute gear
                int gear = getGear(sensors);
                // compute steering
                double steer = getSteer(sensors);

                // normalize steering
                if (steer < -1) {
                    steer = -1;
                }
                if (steer > 1) {
                    steer = 1;
                }

                // set accel and brake from the joint accel/brake command
                double accel, brake;
                if (accel_and_brake > 0) {
                    accel = accel_and_brake;
                    brake = 0;
                } else {
                    accel = 0;
                    // apply ABS to brake
                    brake = filterABS(sensors, -accel_and_brake);
                }

                clutch = clutching(sensors, clutch);

                // build a CarControl variable and return it
                action.gear = gear;
                action.steering = steer;
                action.accelerate = accel;
                action.brake = brake;
                action.clutch = clutch;
            }
        }

        if (action.gear >= 0) {
            action.gear = getGear(sensors);
        }

        action.brake = filterABS(sensors, action.brake);
        action.clutch = clutching(sensors, action.clutch);

        if (addestramento) {
            try {
                writeCSV(f, sensors);
            } catch (IOException ex) {
            }
        }

        if (guidaAutonoma) {
            predictControl(sensors);
        }
        
        return action;
    }

    private double filterABS(SensorModel sensors, double brake) {
        // convert speed to m/s
        double speed = (double) (sensors.getSpeed() / 3.6);
        // when spedd lower than min speed for abs do nothing
        if (speed < absMinSpeed) {
            return brake;
        }

        // compute the speed of wheels in m/s
        double slip = 0.0f;
        for (int i = 0; i < 4; i++) {
            slip += sensors.getWheelSpinVelocity()[i] * wheelRadius[i];
        }
        // slip is the difference between actual speed of car and average speed of
        // wheels
        slip = speed - slip / 4.0f;
        // when slip too high applu ABS
        if (slip > absSlip) {
            brake = brake - (slip - absSlip) / absRange;
        }

        // check brake is not negative, otherwise set it to zero
        if (brake < 0) {
            return 0;
        } else {
            return brake;
        }
    }

    public double clutching(SensorModel sensors, double clutch) {

        double maxClutch = clutchMax;

        // Check if the current situation is the race start
        if (sensors.getCurrentLapTime() < clutchDeltaTime && getStage() == Stage.RACE
                && sensors.getDistanceRaced() < clutchDeltaRaced) {
            clutch = maxClutch;
        }

        // Adjust the current value of the clutch
        if (clutch > 0) {
            double delta = clutchDelta;
            if (sensors.getGear() < 2) {
                // Apply a stronger clutch output when the gear is one and the race is just
                // started
                delta /= 2;
                maxClutch *= clutchMaxModifier;
                if (sensors.getCurrentLapTime() < clutchMaxTime) {
                    clutch = maxClutch;
                }
            }

            // check clutch is not bigger than maximum values
            clutch = Math.min(maxClutch, clutch);

            // if clutch is not at max value decrease it quite quickly
            if (clutch != maxClutch) {
                clutch -= delta;
                clutch = Math.max((double) 0.0, clutch);
            } // if clutch is at max value decrease it very slowly
            else {
                clutch -= clutchDec;
            }
        }
        return clutch;
    }

    @Override
    public double[] initAngles() {

        double[] angles = new double[19];

        /*
		 * set angles as
		 * {-90,-75,-60,-45,-30,-20,-15,-10,-5,0,5,10,15,20,30,45,60,75,90}
         */
        for (int i = 0; i < 5; i++) {
            angles[i] = -90 + i * 15;
            angles[18 - i] = 90 - i * 15;
        }

        for (int i = 5; i < 9; i++) {
            angles[i] = -20 + (i - 5) * 5;
            angles[18 - i] = 20 - (i - 5) * 5;
        }
        angles[9] = 0;
        return angles;
    }

    public void keyboardCarControl() {
        switch (ch) {
            case 'w' -> {
                acceleraManuale();
            }
            case 's' -> {
                frena();
            }
            case 'a' -> {
                sterzaSXManuale();
            }
            case 'd' -> {
                sterzaDXManuale();
            }
            case 'r' -> {
                retro();
            }
            default -> {
                setDefault();
            }
        }
    }

    public void writeCSV(File file, SensorModel sensors) throws IOException {

        int cls;

            if(ch == 'w' && action.accelerate < 0.7)
                cls = 1;
            else if(ch == 'w')
                cls = 2;
            else if(ch == 's')
            cls = 3;
            else if(ch == 'a' && action.steering < 0.15) 
            cls = 4;
            else if(ch=='a' && action.steering < 0.25) 
            cls = 5;
            else if(ch=='a') 
            cls = 6;
            else if(ch=='d' && action.steering > - 0.15)
            cls = 7;
            else if(ch=='d' && action.steering > - 0.25)
            cls = 8;
            else if(ch=='d')
            cls = 9;
            else if(ch == 'r')
            cls = 10;
            else
                cls = -1;

        try (BufferedWriter bw = new BufferedWriter(new FileWriter(file, true))) {
            bw.append(minMaxNormalizer(sensors.getTrackPosition(), -2 , 2) + "; ");
            bw.append(minMaxNormalizer(sensors.getTrackEdgeSensors()[3], -1, 200) + "; ");
            bw.append(minMaxNormalizer(sensors.getTrackEdgeSensors()[6], -1, 200) + "; ");
            bw.append(minMaxNormalizer(sensors.getTrackEdgeSensors()[8], -1, 200) + "; ");
            bw.append(minMaxNormalizer(sensors.getTrackEdgeSensors()[9], -1, 200) + "; ");
            bw.append(minMaxNormalizer(sensors.getTrackEdgeSensors()[10], -1, 200) + "; ");
            bw.append(minMaxNormalizer(sensors.getTrackEdgeSensors()[12], -1, 200) + "; ");
            bw.append(minMaxNormalizer(sensors.getTrackEdgeSensors()[15], -1, 200)+ "; ");
            bw.append(minMaxNormalizer(sensors.getAngleToTrackAxis(), -java.lang.Math.PI, java.lang.Math.PI ) + "; ");
            bw.append(minMaxNormalizer(sensors.getSpeed(), 0, 260) + "; ");
            bw.append(cls + "\n");
        }
    }

    public void predictControl(SensorModel sensors) {
        //valore di k per il K-NN. Se voglio usare NN, allora k=1 altrimenti k= (es) 5
        //int k = 3;
/*
        DrivingData dd = new DrivingData(
                (sensors.getTrackPosition() - trackPosMean) / trackPosSTD,
                (sensors.getTrackEdgeSensors()[3] - sensorSX3Mean) / sensorSX3STD, //SX3
                (sensors.getTrackEdgeSensors()[6] - sensorSX2Mean) / sensorSX2STD, //SX2
                (sensors.getTrackEdgeSensors()[8] - sensorSX1Mean) / sensorSX1STD, //SX1
                (sensors.getTrackEdgeSensors()[9] - sensorCMean) / sensorCSTD,//CC
                (sensors.getTrackEdgeSensors()[10] - sensorDX1Mean) / sensorDX1STD, //DX1
                (sensors.getTrackEdgeSensors()[12] - sensorDX2Mean) / sensorDX2STD,//DX2
                (sensors.getTrackEdgeSensors()[15] - sensorDX3Mean) / sensorDX3STD, //DX3
                (sensors.getAngleToTrackAxis() - angleMean) / angleSTD,
                (sensors.getSpeed() - speedMean) / speedSTD
        );*/

        DrivingData dd = new DrivingData(
                minMaxNormalizer(sensors.getTrackPosition(), -2 , 2),
                minMaxNormalizer(sensors.getTrackEdgeSensors()[3], -1, 200),
                minMaxNormalizer(sensors.getTrackEdgeSensors()[6], -1, 200),
                minMaxNormalizer(sensors.getTrackEdgeSensors()[8], -1, 200),
                minMaxNormalizer(sensors.getTrackEdgeSensors()[9], -1, 200),
                minMaxNormalizer(sensors.getTrackEdgeSensors()[10], -1, 200),
                minMaxNormalizer(sensors.getTrackEdgeSensors()[12], -1, 200),
                minMaxNormalizer(sensors.getTrackEdgeSensors()[15], -1, 200),
                minMaxNormalizer(sensors.getAngleToTrackAxis(), -java.lang.Math.PI, java.lang.Math.PI ),
                minMaxNormalizer(sensors.getSpeed(), 0, 260)      
        );
/*
        DrivingData dd = new DrivingData(
                sensors.getTrackPosition(),
                sensors.getTrackEdgeSensors()[3], //SX3
                sensors.getTrackEdgeSensors()[6], //SX2
                sensors.getTrackEdgeSensors()[8], //SX1
                sensors.getTrackEdgeSensors()[9],//CC
                sensors.getTrackEdgeSensors()[10], //DX1
                sensors.getTrackEdgeSensors()[12],//DX2
                sensors.getTrackEdgeSensors()[15], //DX3
                sensors.getAngleToTrackAxis(),
                sensors.getSpeed()
        );*/

        //int predictedClass = knn.classify(dd, k);
        int predictedClass = nn.findNearestNeighbor(dd).cls;

        System.out.println(predictedClass);
        autoControl(predictedClass);

    }

    private void autoControl(int cls) {
        switch (cls) {
            case 1 -> {
                acceleraAuto1();
            }
            case 2 -> {
                acceleraAuto2();
            }
            case 3 -> {
                frena();
            }
            case 4 -> {
                sterzaSXAuto1();
            }
            case 5 -> {
                sterzaSXAuto2();
            }
            case 6 -> {
                sterzaSXAuto3();
            }
            case 7 -> {
                sterzaDXAuto1();
            }
            case 8 ->{
                sterzaDXAuto2();
            }
            case 9 ->{
                sterzaDXAuto3();
            }
            case 10 -> {
                retro();
            }
            default -> {
                setDefault();
            }
        }
    }

private void acceleraManuale() {
        action.steering = 0;
        action.accelerate += 0.3;
        action.brake = 0;
    }

    private void acceleraAuto1() {
        action.steering = 0;
        action.accelerate = 0.6;
        action.brake = 0;
    }

    private void acceleraAuto2() {
        action.steering = 0;
        action.accelerate = 1;
        action.brake = 0;
    }

    private void frena() {
        if (action.accelerate == 0) {
            action.brake += 0.2;
        }
        action.brake = 1;
        action.steering = 0;
        action.accelerate -= 0.4;
    }

    private void sterzaSXManuale() {
        if (action.steering < 0) {
            action.steering = 0;
        }
        action.steering += 0.1;
        //action.accelerate -= 0.2;
    }

    private void sterzaSXAuto1() {
        if (action.steering < 0) {
            action.steering = 0;
        }
        action.steering = 0.1;
        action.accelerate = 1.0;
    }

    private void sterzaSXAuto2() {
        if (action.steering < 0) {
            action.steering = 0;
        }
        action.steering = 0.2;
        action.accelerate = 0.7;
    }

    private void sterzaSXAuto3() {
        if (action.steering < 0) {
            action.steering = 0;
        }
        action.steering = 0.3;
        action.accelerate = 0;
    }

    private void sterzaDXManuale() {
        if (action.steering > 0) {
            action.steering = 0;
        }
        action.steering += -0.1;
        //action.accelerate -= 0.2;
    }

    private void sterzaDXAuto1() {
        if (action.steering > 0) {
            action.steering = 0;
        }
        action.steering = -0.1;
        action.accelerate = 1.0;
    }

    private void sterzaDXAuto2() {
        if (action.steering > 0) {
            action.steering = 0;
        }
        action.steering = -0.2;
        action.accelerate = 0.7;
    }

    private void sterzaDXAuto3() {
        if (action.steering > 0) {
            action.steering = 0;
        }
        action.steering = -0.3;
        action.accelerate = 0;
    }

    private void retro() {
        if (action.gear >= 0) {
            action.gear = -1;
        } else {
            action.gear = 1;
        }
        if (action.steering > 0) {
            action.steering -= 0.1;
        } else if (action.steering < 0) {
            action.steering += 0.1;
        }
        action.accelerate = 0.4;
    }

    private void setDefault() {
        action.accelerate = 0;
        action.steering = 0;
        action.brake = 0;
    }

    public void normalizerCSV(SensorModel sensors, File f) throws IOException {
        try (BufferedReader reader = new BufferedReader(new FileReader(f))) {
            String line;
            while ((line = reader.readLine()) != null) {
                if (line.startsWith("DistanzaLineaCentrale; SensoreSX3; SensoreSX2; SensoreSX1; SensoreCentrale; SensoreDX1; SensoreDX2; SensoreDX3; AngoloTraccia; Velocità; Classe")) {
                    continue; // Skip header
                }
                
            }
        } catch (IOException e) { }
            try (BufferedWriter bw = new BufferedWriter(new FileWriter(f))) {
                for (int i = 0; i < trackPosList.size(); i++) {
                    bw.append(minMaxNormalizer(sensors.getTrackPosition(), -2 , 2) + "; ");
                    bw.append(minMaxNormalizer(sensors.getTrackEdgeSensors()[3], -1, 200) + "; ");
                    bw.append(minMaxNormalizer(sensors.getTrackEdgeSensors()[6], -1, 200) + "; ");
                    bw.append(minMaxNormalizer(sensors.getTrackEdgeSensors()[8], -1, 200) + "; ");
                    bw.append(minMaxNormalizer(sensors.getTrackEdgeSensors()[9], -1, 200) + "; ");
                    bw.append(minMaxNormalizer(sensors.getTrackEdgeSensors()[10], -1, 200) + "; ");
                    bw.append(minMaxNormalizer(sensors.getTrackEdgeSensors()[12], -1, 200) + "; ");
                    bw.append(minMaxNormalizer(sensors.getTrackEdgeSensors()[15], -1, 200) + "; ");
                    bw.append(minMaxNormalizer(sensors.getAngleToTrackAxis(), -java.lang.Math.PI, java.lang.Math.PI ) + "; ");
                    bw.append(minMaxNormalizer(sensors.getSpeed(), 0, 260) + "; ");
                    bw.append(classList.get(i) + "\n");
                }
            }
        }

        private static double minMaxNormalizer(double sensorValue, double min, double max) {
            return (sensorValue - min) / (max - min);
        }
    }