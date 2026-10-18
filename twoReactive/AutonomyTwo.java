package twoReactive;
import java.util.ArrayList;
import java.util.List;
import java.util.Random;

import com.cyberbotics.webots.controller.Camera;
import com.cyberbotics.webots.controller.CameraRecognitionObject;
import com.cyberbotics.webots.controller.DistanceSensor;
import com.cyberbotics.webots.controller.LED;
import com.cyberbotics.webots.controller.Motor;
import com.cyberbotics.webots.controller.Robot;

public class AutonomyTwo extends Robot {
	private int timeStep;
	private DistanceSensor[] distanceSensor;
	private Motor leftMotor;
	private Motor rightMotor;
	private Camera camera;
	private LED[] leds;

	// Seuils des capteurs IR (~70 = rien, ~750 = contact)
	// A AJUSTER après les tests
	private static final double SEUIL_MUR = 80;     // un mur est détecté
	private static final double SEUIL_AVANT = 100;  // mur devant -> il faut tourner
	private static final double SEUIL_PROCHE = 200; // trop près du mur de droite

	// Nombre de pas sans mur à droite avant d'abandonner le suivi (~4 s)
	private static final int MAX_PAS_SANS_MUR = 60;

	// Nombre de pas de suivi avant de lâcher le mur (1500 x 64 ms = ~96 s)
	// Valeur choisie après tests (limite 900 s) : 400 -> 1/3 réussite sur obstacles_challenge,
	// 1500 -> 8/9 réussites sur les 4 labyrinthes
	// -> évite de tourner sans fin autour d'un mur "île"
	private static final int MAX_PAS_SUIVI = 1500;

	// Distance (x caméra) en dessous de laquelle on s'arrête devant la cible
	// A AJUSTER : regarder les valeurs affichées dans la console
	private static final double DIST_ARRET = 0.1;
	// Vitesse de base quand on va vers la cible
	private static final double VITESSE_CIBLE = 40;
	// Force de la correction de direction vers la cible
	private static final double GAIN_ROTATION = 100;
	// Nombre de pas sans voir la cible avant de reprendre l'exploration (~1 s)
	private static final int MAX_PAS_SANS_CIBLE = 15;

	// Etat courant de l'agent :
	// "CHERCHER_MUR", "SUIVRE_MUR", "S_ECHAPPER", "ALLER_CIBLE" ou "ARRIVE"
	private String etat = "CHERCHER_MUR";
	// Compte depuis combien de pas on n'a plus de mur à droite
	private int pasSansMur = 0;
	// Compte depuis combien de pas on suit le mur
	private int pasSuivi = 0;
	// Nombre de pas de rotation restants pendant l'échappement
	private int pasRotation = 0;
	// Compte depuis combien de pas on a perdu la cible de vue
	private int pasSansCible = 0;
	// Générateur de nombres aléatoires (créé une seule fois)
	private Random rand = new Random();


	public AutonomyTwo() {
		timeStep = 64;  // set the control time step

		// Sensors initialization
		// IR distance sensors
		distanceSensor = new DistanceSensor[8];
		String[] sensorNames = {
				"ps0", "ps1", "ps2", "ps3",
				"ps4", "ps5", "ps6", "ps7"
		};

		for (int i = 0; i < 8; i++) {
			distanceSensor[i] = this.getDistanceSensor(sensorNames[i]);
			distanceSensor[i].enable(timeStep);
		}

		// Camera
		camera=this.getCamera("camera");
		camera.enable(timeStep);
		camera.recognitionEnable(timeStep);

		// Actuators initialization
		// Motors
		leftMotor = this.getMotor("left wheel motor");
		rightMotor = this.getMotor("right wheel motor");
		leftMotor.setPosition(Double.POSITIVE_INFINITY);
		rightMotor.setPosition(Double.POSITIVE_INFINITY);
		leftMotor.setVelocity(0.0);
		rightMotor.setVelocity(0.0);

		// LEDS
		leds = new LED[10];
		String[] ledsNames = {
				"led0", "led1", "led2", "led3",
				"led4", "led5", "led6", "led7",
				"led8", "led9"
		};
		for (int i = 0; i < 10; i++) {
			leds[i] = this.getLED(ledsNames[i]);
		}
	}



	/**
	 * The main method of the robot behaviour
	 * Comportement réactif : suivi de mur à droite (règle de la main droite)
	 * A chaque pas de temps : percevoir -> décider -> agir
	 */	
	public void run() {
		// main control loop: perform simulation steps of timeStep milliseconds
		// and leave the loop when the simulation is over
		while (step(timeStep) != -1) {

			// 1. PERCEVOIR : lire les 8 capteurs IR
			double[] dist = readDistanceSensorValues();

			boolean murDevant  = dist[0] > SEUIL_AVANT || dist[7] > SEUIL_AVANT;
			boolean murDroite  = dist[1] > SEUIL_MUR || dist[2] > SEUIL_MUR;
			boolean tropProche = dist[1] > SEUIL_PROCHE || dist[2] > SEUIL_PROCHE;
			boolean murGauche  = dist[5] > SEUIL_MUR || dist[6] > SEUIL_MUR;

			// La caméra voit-elle la cible ? (null si non)
			CameraRecognitionObject cible = targetDetected(cameraDetection());

			// PRIORITÉ : si la cible est vue, on abandonne l'exploration
			if (cible != null && !etat.equals("ALLER_CIBLE") && !etat.equals("ARRIVE")) {
				etat = "ALLER_CIBLE";
				pasSansCible = 0;
			}

			// 2. DÉCIDER + 3. AGIR, selon l'état courant
			if (etat.equals("CHERCHER_MUR")) {
				// Avancer tout droit jusqu'à trouver un mur devant
				if (murDevant) {
					etat = "SUIVRE_MUR";
					pasSansMur = 0;
					pasSuivi = 0;
				} else if (murDroite) {
					move(30, 50);    // mur à droite -> s'en écarter vers la gauche
				} else if (murGauche) {
					move(50, 30);    // mur à gauche -> s'en écarter vers la droite
				} else {
					move(50, 50);    // rien -> avancer
				}

			} else if (etat.equals("SUIVRE_MUR")) {
				pasSuivi++;
				if (pasSuivi > MAX_PAS_SUIVI) {
					// Suivi depuis trop longtemps : on lâche le mur
					// et on pivote d'un angle aléatoire (~60° à ~290°)
					etat = "S_ECHAPPER";
					pasRotation = 8 + rand.nextInt(33);
				} else if (murDevant) {
					move(-40, 40);   // mur devant -> pivoter à gauche (le mur passe à droite)
					pasSansMur = 0;
				} else if (tropProche) {
					move(30, 50);    // trop près du mur droit -> s'écarter vers la gauche
					pasSansMur = 0;
				} else if (murDroite) {
					move(50, 50);    // mur à bonne distance à droite -> longer
					pasSansMur = 0;
				} else {
					move(50, 15);    // plus de mur à droite -> tourner à droite pour le retrouver
					pasSansMur++;
					if (pasSansMur > MAX_PAS_SANS_MUR) {
						etat = "CHERCHER_MUR";   // mur perdu depuis trop longtemps
					}
				}

			} else if (etat.equals("S_ECHAPPER")) {
				// Pivoter sur place pendant pasRotation pas, puis repartir tout droit
				move(-40, 40);
				pasRotation--;
				if (pasRotation <= 0) {
					etat = "CHERCHER_MUR";
				}

			} else if (etat.equals("ALLER_CIBLE")) {
				if (cible == null) {
					// Cible perdue de vue : on avance encore un peu, puis on abandonne
					move(VITESSE_CIBLE, VITESSE_CIBLE);
					pasSansCible++;
					if (pasSansCible > MAX_PAS_SANS_CIBLE) {
						etat = "CHERCHER_MUR";
					}
				} else {
					pasSansCible = 0;
					double[] pos = cible.getPosition();
					double x = pos[0];   // profondeur : distance devant le robot
					double y = pos[1];   // > 0 : cible à gauche, < 0 : cible à droite
					System.out.println("Cible vue : x = " + x + "  y = " + y);

					if (x < DIST_ARRET) {
						etat = "ARRIVE";   // assez près : on s'arrête
					} else {
						// Tourner proportionnellement à y pour garder la cible en face
						double correction = GAIN_ROTATION * y;
						move(VITESSE_CIBLE - correction, VITESSE_CIBLE + correction);
					}
				}

			} else if (etat.equals("ARRIVE")) {
				// Arrivé près de la cible : arrêt et toutes les LEDs allumées
				move(0, 0);
				for (int i = 0; i < 10; i++) {
					setLED(i, true);
				}
			}
		}
	}
	
	/**
	 *
	 * @return a double array with values for each IR sensor
	 * Each value is between approx. [67 ; 750 (very close - contact)]
	 * (see https://cyberbotics.com/doc/guide/epuck)
	 */
	protected double[] readDistanceSensorValues() {
		// read sensors outputs
		double[] psValues = {0, 0, 0, 0, 0, 0, 0, 0};
		for (int i = 0; i < 8 ; i++)
			psValues[i] = distanceSensor[i].getValue();

		return psValues;
	}

	/**
	 *  Set powers to left and right motors
	 * @param left : a value between [-100;100]%
	 * @param right : a value between [-100;100]%
	 */
	protected void move(double left, double right) {
		double max=6.2;
		getMotor("left wheel motor").setVelocity(left * max / 100);
		getMotor("right wheel motor").setVelocity(right * max / 100);
	}

	/**
	 * Switch on / off a LED according to its num ([0;9])
	 * @param num
	 * @param on : true if the LED is to be switched on,
	 * or false if the LED is to be switched off
	 */
	protected void setLED(int num, boolean on) {
		if(num < 10) {
			leds[num].set(on ? 1 : 0);
		}
	}

	/**
	 *
	 * @return an empty list if nothing is detected by the camera,
	 * a list of CameraRecognitionObject otherwise (see https://cyberbotics.com/doc/reference/camera#camera-recognition-object)
	 */
	protected List<CameraRecognitionObject> cameraDetection() {
		ArrayList<CameraRecognitionObject> detected=new ArrayList<>();
		int nb=camera.getRecognitionNumberOfObjects();
		if(nb >0) {
			CameraRecognitionObject[] objects=camera.getRecognitionObjects();
			for(int i=0;i<objects.length;i++) {
				detected.add(objects[i]);
			}
		}
		return detected;
	}

	/**
	 * Look in a List of camera detected objects if the target is one of them
	 * @param detected: a List of camera detected objects
	 * @return the target (a specific CameraRecognitionObject) or null
	 */
	protected CameraRecognitionObject targetDetected(List<CameraRecognitionObject> detected) {
		for(CameraRecognitionObject ob:detected) {
			if(ob.getModel().compareTo("cible") == 0)
				return ob;
		}
		return null;
	}

	/**
	 * Look in a List of camera detected objects if other robots are recognized
	 * @param detected: a List of camera detected objects
	 * @return a List of CameraRecognitionObject representing the other robots
	 */
	protected List<CameraRecognitionObject> otherRobotsDetected(List<CameraRecognitionObject> detected) {
		ArrayList<CameraRecognitionObject> robots=new ArrayList<>();
		for(CameraRecognitionObject ob:detected) {
			if(ob.getModel().compareTo("e-puck") == 0)
				robots.add(ob);
		}
		return robots;
	}


	public static void main(String[] args) {
		AutonomyTwo controller = new AutonomyTwo();
		controller.run();
	}

}