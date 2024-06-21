package scr;

public class DrivingData {
    private final double trackPos;
    private final double sensorSX1;
    private final double sensorSX2;
    private final double sensorSX3;
    private final double sensorC;
    private final double sensorDX1;
    private final double sensorDX2;
    private final double sensorDX3;
    private final double angle;
    private final double speed;
    
    public double[] features = new double[10];
    
    public int cls;

    /*
    Chiamo questo costruttore quando ho la classe di appartenenza e sto costruendo il dataset. 
    In alternativa, quando voglio classificare un nuovo campione, uso l'altro costruttore.
    */
    public DrivingData(double trackPos, double sensorSX1, double sensorSX2, double sensorSX3, double sensorC, double sensorDX1, double sensorDX2, double sensorDX3, double angle, double speed,int cls) {
        this.trackPos = trackPos;
        this.sensorSX1 = sensorSX1;
        this.sensorSX2 = sensorSX2;
        this.sensorSX3 = sensorSX3;
        this.sensorC = sensorC;
        this.sensorDX1 = sensorDX1;
        this.sensorDX2 = sensorDX2;
        this.sensorDX3 = sensorDX3;
        this.angle = angle;
        this.speed = speed;
    
        features = new double[]{
            trackPos, sensorSX1, sensorSX2, sensorSX3, sensorC, sensorDX1, sensorDX2, sensorDX3, angle, speed
        };
        
        this.cls = cls;
    }

    public DrivingData(double trackPos, double sensorSX1, double sensorSX2, double sensorSX3, double sensorC, double sensorDX1, double sensorDX2, double sensorDX3, double angle, double speed) {
        this.trackPos = trackPos;
        this.sensorSX1 = sensorSX1;
        this.sensorSX2 = sensorSX2;
        this.sensorSX3 = sensorSX3;
        this.sensorC = sensorC;
        this.sensorDX1 = sensorDX1;
        this.sensorDX2 = sensorDX2;
        this.sensorDX3 = sensorDX3;
        this.angle = angle;
        this.speed = speed;
        
        features = new double[]{
            trackPos, sensorSX1, sensorSX2, sensorSX3, sensorC, sensorDX1, sensorDX2, sensorDX3, angle, speed
        };
        this.cls = -1;
    }

    /*
    Questo costruttore prende la stringa dal file csv e costruisce il DrivingData
    */
    public DrivingData (String line){
        String[] parts = line.split(";");
        this.trackPos = Double.parseDouble(parts[0].trim());
        this.sensorSX1 = Double.parseDouble(parts[1].trim());
        this.sensorSX2 = Double.parseDouble(parts[2].trim());
        this.sensorSX3 = Double.parseDouble(parts[3].trim());
        this.sensorC = Double.parseDouble(parts[4].trim());
        this.sensorDX1 = Double.parseDouble(parts[5].trim());
        this.sensorDX2 = Double.parseDouble(parts[6].trim());
        this.sensorDX3 = Double.parseDouble(parts[7].trim());
        this.angle = Double.parseDouble(parts[8].trim());
        this.speed = Double.parseDouble(parts[9].trim());
        this.cls = Integer.parseInt(parts[10].trim());
        
        features = new double[]{
            trackPos, sensorSX1, sensorSX2, sensorSX3, sensorC, sensorDX1, sensorDX2, sensorDX3, angle, speed
        };
    }
 
    public double distance(DrivingData other) {
        return Math.sqrt(Math.pow(this.trackPos - other.trackPos, 2)
                + Math.pow(this.sensorSX1 - other.sensorSX1, 2)
                + Math.pow(this.sensorSX2 - other.sensorSX2, 2)
                + Math.pow(this.sensorSX2 - other.sensorSX3, 2)
                + Math.pow(this.sensorC - other.sensorC, 2)
                + Math.pow(this.sensorDX1 - other.sensorDX1, 2)
                + Math.pow(this.sensorDX2 - other.sensorDX2, 2)
                + Math.pow(this.sensorDX3 - other.sensorDX3, 2)
                + Math.pow(this.angle - other.angle, 2)
                + Math.pow(this.speed - other.speed, 2));
    }
    
    public double getCoordinate(int axis) {
        switch (axis) {
            case 0 -> {
                return trackPos;
            }
            case 1 -> {
                return sensorSX1;
            }
            case 2 -> {
                return sensorSX2;
            }
            case 3 -> {
                return sensorSX3;
            }
            case 4 -> {
                return sensorC;
            }
            case 5 -> {
                return sensorDX1;
            }
            case 6 -> {
                return sensorDX2;
            }
            case 7 -> {
                return sensorDX2;
            }
            case 8 -> {
                return angle;
            }
            case 9 -> {
                return speed;
            }
            default -> throw new IllegalArgumentException("Invalid axis: " + axis);
        }
    }
    
}