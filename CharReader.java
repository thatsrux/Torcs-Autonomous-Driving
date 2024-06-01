package scr;

import java.awt.FlowLayout;
import java.awt.event.KeyAdapter;
import java.awt.event.KeyEvent;
import javax.swing.JFrame;
import javax.swing.JTextField;

public class CharReader extends JFrame {
    private JTextField inputField;

    /* MODIFICA AGGIUNTA ATTRIBUTO SIMPLEDRIVER */
    private SimpleDriver sd;

    public CharReader(SimpleDriver sd) {

        this.sd = sd;

        // Set up the frame
        setTitle("Continuous Character Reader");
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
                System.out.println("You pressed: " + ch);

                int x = -2;
                /* MODIFICA SETTAGGIO ACC DI SIMPLEDRIVER */
                if (ch == 'w'){
                    x = 1;
                    sd.setAcc(x);
                } else if (ch == 's'){
                    x = 0;
                    sd.setAcc(x);
                }

                // Clear the text field
                inputField.setText("");

                // Exit if 'q' is pressed
                if (ch == 'p') {
                    System.exit(0);
                }
            }
        });

        // Make the frame visible
        setVisible(true);
    }
}

