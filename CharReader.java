package scr;

import java.awt.FlowLayout;
import java.awt.event.KeyAdapter;
import java.awt.event.KeyEvent;
import javax.swing.JFrame;
import javax.swing.JTextField;

public class CharReader extends JFrame {

    private JTextField inputField;
    private SimpleDriver sd;
    private SensorModel sensors;

    public CharReader(SimpleDriver sd) {
        this.sd = sd;

        // Set up the frame
        setSize(300, 100);
        setDefaultCloseOperation(JFrame.EXIT_ON_CLOSE);
        setLayout(new FlowLayout());

        // Initialize the text field for input
        inputField = new JTextField(20);
        add(inputField);

        // Add key listener to the text field
        inputField.addKeyListener(new KeyAdapter() {
            @Override
            public void keyTyped(KeyEvent e) {
                char ch = e.getKeyChar();

                // Clear the text field
                inputField.setText("");

                switch (ch) {
                    case 'w' -> {
                        sd.action.accelerate = Math.log(sd.action.accelerate + 2);
                        sd.action.steering = 0;
                        sd.action.brake = 0;
                    }
                    case 's' -> {
                        sd.action.brake = Math.log(sd.action.brake + 2);
                        sd.action.accelerate = 0;
                        sd.action.steering = 0;
                    }
                    case 'a' -> {
                        sd.action.accelerate -= 0.2;
                        sd.action.brake = 0;
                        if (sd.action.steering < 0) {
                            sd.action.steering = 0;
                        }
                        sd.action.steering += 0.1;
                    }
                    case 'd' -> {
                        sd.action.brake = 0;
                        sd.action.accelerate -= 0.2;
                        if (sd.action.steering > 0) {
                            sd.action.steering = 0;
                        }
                        sd.action.steering += -0.1;
                    }
                    case 'r' -> {
                        if (sd.action.gear > 0) {
                            sd.action.gear = -1;
                        } else {
                            sd.action.gear = 0;
                        }
                        
                    }
                    default -> {
                        sd.action.accelerate = 0;
                        sd.action.brake = 0;
                        sd.action.steering = 0;
                    }
                }

                // Exit if 'p' is pressed
                if (ch == 'p') {
                    System.exit(0);
                }
            }
        });

        // Make the frame visible
        setVisible(true);
    }

}
