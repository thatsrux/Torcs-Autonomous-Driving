package scr;

import java.awt.FlowLayout;
import java.awt.event.KeyAdapter;
import java.awt.event.KeyEvent;
import javax.swing.JFrame;
import javax.swing.JTextField;

public class CharReader extends JFrame {

    private JTextField inputField;
    private final SimpleDriver sd;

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
                sd.ch = ch;

                if(ch == 'l'){
                    sd.lettura = !sd.lettura;
                } else {
                    sd.keyboardCarControl();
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
