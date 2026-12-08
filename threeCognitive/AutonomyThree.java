package threeCognitive;
import java.util.ArrayList;
import java.util.List;
import java.util.Random;

import com.cyberbotics.webots.controller.Camera;
import com.cyberbotics.webots.controller.CameraRecognitionObject;
import com.cyberbotics.webots.controller.DistanceSensor;
import com.cyberbotics.webots.controller.Emitter;
import com.cyberbotics.webots.controller.LED;
import com.cyberbotics.webots.controller.Motor;
import com.cyberbotics.webots.controller.PositionSensor;
import com.cyberbotics.webots.controller.Receiver;
import com.cyberbotics.webots.controller.Robot;


public class AutonomyThree extends Robot {
	private int timeStep;
	private DistanceSensor[] distanceSensor;	
	private Motor leftMotor;
	private Motor rightMotor;
	private PositionSensor leftMotorSensor;
	private PositionSensor rightMotorSensor;
	private double encoder_unit=159.23;
	private Odometry odometry;	
	private Camera camera;
	private Emitter emitter;
	private Receiver receiver;
	private LED[] leds;

	// Seuils des capteurs IR (~70 = rien, ~750 = contact)
	// A AJUSTER après les tests
	private static final double SEUIL_AVANT = 100;  // obstacle juste devant
	private static final double SEUIL_COTE = 150;   // obstacle devant sur le côté

	// Vitesses
	private static final double VITESSE = 60;        // vitesse en exploration
	private static final double GAIN_CAP = 40;       // correction pour garder un cap

	// Places autour de la cible : chaque robot a sa place sur un cercle autour de la cible,
	// à l'angle numero * 45° (epuck0 à 0°, epuck1 à 45°, ...) -> pas de bouchon d'un seul côté
	private static final double RAYON_PLACE = 0.13;     // cercle des places (le Supervisor accepte 0.25)
	private static final double RAYON_APPROCHE = 0.4;   // on passe d'abord par un point plus loin, dans le même axe
	private static final double DIST_POINT = 0.05;      // distance pour considérer un point atteint
	// Fin de l'approche à la caméra (plus précis que l'odométrie)
	private static final double DIST_ARRET_CAMERA = 0.09;  // distance (x caméra) où on s'arrête devant la cible
	private static final double GAIN_ROTATION = 100;       // correction pour garder la cible en face
	// Zone autour de la cible où le Supervisor compte le robot (+/- 0.25 m en x et en y)
	private static final double ZONE_SUPERVISOR = 0.25;
	// Nombre de pas en ligne droite après avoir évité un obstacle en REJOINDRE
	private static final int PAS_CONTOURNEMENT = 8;
	// Décalage entre le centre du robot et la caméra (m)
	private static final double OFFSET_CAMERA = 0.03;

	// Grille des cases visitées (cases de 0.5 m, la caméra voit à 0.5 m)
	// Zone couverte : x de -2.5 à 2.5, y de -1.5 à 1.5 (la cible est dans x [-2;2], y [-1;1])
	private static final double TAILLE_CASE = 0.5;
	private static final double X_MIN = -2.5;
	private static final double Y_MIN = -1.5;
	private static final int NB_COL = 10;
	private static final int NB_LIG = 6;
	// visites[col][lig] = nombre de passages (de ce robot et des autres)
	private int[][] visites = new int[NB_COL][NB_LIG];
	// Dernière case où on était (pour savoir quand on change de case)
	private int colCourante = -1;
	private int ligCourante = -1;

	// Etat courant de l'agent :
	// "EVENTAIL", "EXPLORER", "TOURNER", "ALLER_CIBLE", "REJOINDRE" ou "ARRIVE"
	private String etat = "EVENTAIL";

	// Numéro du robot (epuck0 -> 0, epuck1 -> 1, ...)
	private int numero = 0;
	// Cap (angle dans le repère du monde) que le robot essaie de suivre
	private double capVoulu = 0;

	// Position de la cible dans le repère du monde, si quelqu'un l'a vue
	private boolean cibleConnue = false;
	private double xCible;
	private double yCible;

	// Vrai quand on a atteint le point d'approche et qu'on va maintenant vers sa place
	private boolean surLeCercle = false;

	// Compteurs
	private int pasContournement = 0;

	// Générateur de nombres aléatoires (pour départager deux cases égales)
	private Random rand = new Random();


	public AutonomyThree() {
		timeStep = 64;  // set the control time step
				
		odometry = new Odometry(); // to compute a relative position (if needed)
				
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

		//  WiFi communication
		emitter=getEmitter("emitter");
		receiver=getReceiver("receiver");
		receiver.enable(timeStep);

		// Actuators initialization
		// Motors
		leftMotor = this.getMotor("left wheel motor");
		rightMotor = this.getMotor("right wheel motor");
		leftMotor.setPosition(Double.POSITIVE_INFINITY);
		rightMotor.setPosition(Double.POSITIVE_INFINITY);
		leftMotor.setVelocity(0.0);
		rightMotor.setVelocity(0.0);

		// Motor sensors : to compute relative position
		leftMotorSensor = this.getPositionSensor("left wheel sensor");
		rightMotorSensor = this.getPositionSensor("right wheel sensor");
		leftMotorSensor.enable(timeStep);
		rightMotorSensor.enable(timeStep);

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
	 */	
	public void run() {		
		
		// if necessary - allow the computation of the relative position of the robot
		initLocalisation(); 
		
		// Eventail : chaque robot part avec un angle différent selon son numéro
		// (0°, 45°, 90°, ... -> les 8 robots couvrent toutes les directions)
		capVoulu = numero * Math.PI / 4;

		// main control loop: perform simulation steps of timeStep milliseconds
		// and leave the loop when the simulation is over
		while (step(timeStep) != -1) {

			// 1. PERCEVOIR
			localise(false);                          // mettre à jour sa position
			double[] dist = readDistanceSensorValues();
			boolean obstacleDevant = dist[0] > SEUIL_AVANT || dist[7] > SEUIL_AVANT
					|| dist[1] > SEUIL_COTE || dist[6] > SEUIL_COTE;
			CameraRecognitionObject cible = targetDetected(cameraDetection());

			// Lire tous les messages reçus des autres robots
			lireMessages();

			// Noter la case où on se trouve (et prévenir les autres si elle est nouvelle)
			noterCaseCourante();

			// LEDs allumées dès qu'on pense être dans la zone du Supervisor
			if (cibleConnue) {
				Double[] p = getPosition();
				boolean dansLaZone = Math.abs(p[0] - xCible) < ZONE_SUPERVISOR
						&& Math.abs(p[1] - yCible) < ZONE_SUPERVISOR;
				for (int i = 0; i < 10; i++) {
					setLED(i, dansLaZone);
				}
			}

			// PRIORITÉ : si la caméra voit la cible et que personne ne l'a encore trouvée
			if (cible != null && !cibleConnue) {
				etat = "ALLER_CIBLE";
			}

			// 2. DÉCIDER + 3. AGIR, selon l'état courant
			if (etat.equals("EVENTAIL") || etat.equals("TOURNER")) {
				// Pivoter sur place jusqu'à être tourné vers capVoulu
				double erreur = ecartAngle(capVoulu, odometry.getTheta());
				if (Math.abs(erreur) < 0.15) {
					etat = "EXPLORER";
				} else if (erreur > 0) {
					move(-30, 30);   // tourner à gauche
				} else {
					move(30, -30);   // tourner à droite
				}

			} else if (etat.equals("EXPLORER")) {
				// Aller tout droit jusqu'à un obstacle ou le bord de la zone
				if (obstacleDevant || prochainPasHorsZone()) {
					capVoulu = choisirNouveauCap(true);
					etat = "TOURNER";
				} else {
					suivreCap(capVoulu, VITESSE);
				}

			} else if (etat.equals("ALLER_CIBLE")) {
				// Premier à voir la cible : on calcule sa position et on prévient tout le monde,
				// puis on va à sa place autour de la cible comme les autres robots
				double[] pos = cible.getPosition();
				calculerPositionCible(pos[0], pos[1]);   // x : devant, y : à gauche
				broadcastMessage("CIBLE;" + xCible + ";" + yCible);
				System.out.println(getName() + " : cible trouvee en (" + xCible + " ; " + yCible + ")");
				etat = "REJOINDRE";

			} else if (etat.equals("REJOINDRE")) {
				// Aller à SA place autour de la cible, en 2 temps :
				//  1. le point d'approche (à 0.4 m de la cible, dans l'axe de sa place), en évitant les obstacles
				//  2. sa place (à 0.13 m de la cible), en ligne droite vers le centre
				// Comme chaque robot arrive par son propre axe, ils ne se gênent pas.
				double angle = numero * Math.PI / 4;
				double rayon = surLeCercle ? RAYON_PLACE : RAYON_APPROCHE;
				double xBut = xCible + rayon * Math.cos(angle);
				double yBut = yCible + rayon * Math.sin(angle);

				Double[] pos = getPosition();
				double distance = Math.hypot(xBut - pos[0], yBut - pos[1]);

				if (surLeCercle && cible != null) {
					// Etape 2 et la caméra voit la cible : on se guide avec la caméra
					// (la vraie distance, donc les erreurs d'odométrie ne comptent plus)
					double[] posCam = cible.getPosition();
					double x = posCam[0];   // distance devant le robot
					double y = posCam[1];   // > 0 : cible à gauche, < 0 : cible à droite
					if (x < DIST_ARRET_CAMERA) {
						etat = "ARRIVE";
					} else {
						double correction = GAIN_ROTATION * y;
						move(VITESSE / 2 - correction, VITESSE / 2 + correction);
					}
				} else if (distance < DIST_POINT) {
					if (surLeCercle) {
						etat = "ARRIVE";        // on est à sa place
					} else {
						surLeCercle = true;     // point d'approche atteint -> on rentre vers sa place
					}
				} else if (obstacleDevant && !surLeCercle) {
					// Obstacle : pivoter du côté le plus libre
					if (dist[0] + dist[1] > dist[7] + dist[6]) {
						move(-30, 30);   // obstacle plutôt à droite -> tourner à gauche
					} else {
						move(30, -30);   // obstacle plutôt à gauche -> tourner à droite
					}
					pasContournement = PAS_CONTOURNEMENT;
				} else if (pasContournement > 0 && !surLeCercle) {
					// Avancer un peu tout droit pour dépasser l'obstacle
					move(VITESSE, VITESSE);
					pasContournement--;
				} else {
					double cap = Math.atan2(yBut - pos[1], xBut - pos[0]);
					suivreCap(cap, surLeCercle ? VITESSE / 2 : VITESSE);   // plus lent pour la fin
				}

			} else if (etat.equals("ARRIVE")) {
				// Arrivé à sa place : arrêt (les LEDs sont gérées plus haut, selon la zone)
				move(0, 0);
			}
		}
	}

	/**
	 * Lit tous les messages reçus et met à jour la mémoire du robot.
	 * 2 types de messages :
	 *  - "VISITE;col;lig" : un autre robot est entré dans cette case
	 *  - "CIBLE;x;y"      : un autre robot a vu la cible à cette position
	 */
	private void lireMessages() {
		String message = checkMailBox();
		while (message != null) {
			String[] morceaux = message.split(";");

			if (morceaux[0].equals("VISITE")) {
				int col = Integer.parseInt(morceaux[1]);
				int lig = Integer.parseInt(morceaux[2]);
				visites[col][lig]++;

			} else if (morceaux[0].equals("CIBLE") && !cibleConnue) {
				cibleConnue = true;
				xCible = Double.parseDouble(morceaux[1]);
				yCible = Double.parseDouble(morceaux[2]);
				System.out.println(getName() + " : message recu, cible en (" + xCible + " ; " + yCible + ")");
				// On arrête de chercher et on va vers la cible
				if (!etat.equals("ARRIVE")) {
					etat = "REJOINDRE";
				}
			}
			message = checkMailBox();
		}
	}

	/**
	 * Regarde dans quelle case de la grille se trouve le robot.
	 * Si c'est une nouvelle case, on la compte et on prévient les autres.
	 */
	private void noterCaseCourante() {
		Double[] pos = getPosition();
		int col = (int) Math.floor((pos[0] - X_MIN) / TAILLE_CASE);
		int lig = (int) Math.floor((pos[1] - Y_MIN) / TAILLE_CASE);

		if (col < 0 || col >= NB_COL || lig < 0 || lig >= NB_LIG) {
			return;   // hors de la grille
		}
		if (col != colCourante || lig != ligCourante) {
			colCourante = col;
			ligCourante = lig;
			visites[col][lig]++;
			broadcastMessage("VISITE;" + col + ";" + lig);
		}
	}

	/**
	 * Choisit la case voisine la moins visitée et renvoie le cap pour y aller.
	 * @param obstacleDevant : si vrai, on ne choisit pas une case qui est devant nous
	 * @return le nouveau cap (angle dans le repère du monde)
	 */
	private double choisirNouveauCap(boolean obstacleDevant) {
		double meilleurCap = capVoulu + Math.PI;   // par défaut : demi-tour
		int meilleurNbVisites = Integer.MAX_VALUE;

		// On regarde les 8 cases autour de la case courante
		for (int dc = -1; dc <= 1; dc++) {
			for (int dl = -1; dl <= 1; dl++) {
				int col = colCourante + dc;
				int lig = ligCourante + dl;
				if ((dc == 0 && dl == 0) || col < 0 || col >= NB_COL || lig < 0 || lig >= NB_LIG) {
					continue;   // case courante ou hors de la grille
				}

				// Cap vers le centre de cette case
				Double[] pos = getPosition();
				double xCentre = X_MIN + (col + 0.5) * TAILLE_CASE;
				double yCentre = Y_MIN + (lig + 0.5) * TAILLE_CASE;
				double cap = Math.atan2(yCentre - pos[1], xCentre - pos[0]);

				// Si un obstacle est devant, on ignore les cases dans cette direction (+/- 60°)
				if (obstacleDevant && Math.abs(ecartAngle(cap, odometry.getTheta())) < Math.PI / 3) {
					continue;
				}

				// Garder la case la moins visitée (au hasard en cas d'égalité)
				if (visites[col][lig] < meilleurNbVisites
						|| (visites[col][lig] == meilleurNbVisites && rand.nextBoolean())) {
					meilleurNbVisites = visites[col][lig];
					meilleurCap = cap;
				}
			}
		}
		return meilleurCap;
	}

	/**
	 * @return vrai si, en continuant tout droit, le robot va sortir de la zone de recherche
	 */
	private boolean prochainPasHorsZone() {
		Double[] pos = getPosition();
		double xSuivant = pos[0] + 0.1 * Math.cos(odometry.getTheta());
		double ySuivant = pos[1] + 0.1 * Math.sin(odometry.getTheta());
		return xSuivant < X_MIN || xSuivant > X_MIN + NB_COL * TAILLE_CASE
				|| ySuivant < Y_MIN || ySuivant > Y_MIN + NB_LIG * TAILLE_CASE;
	}

	/**
	 * Calcule la position de la cible dans le repère du monde
	 * à partir de ce que voit la caméra (x devant, y à gauche).
	 */
	private void calculerPositionCible(double x, double y) {
		Double[] pos = getPosition();
		double theta = odometry.getTheta();
		double devant = x + OFFSET_CAMERA;
		xCible = pos[0] + devant * Math.cos(theta) - y * Math.sin(theta);
		yCible = pos[1] + devant * Math.sin(theta) + y * Math.cos(theta);
		cibleConnue = true;
	}

	/**
	 * Avance en corrigeant la direction pour suivre un cap donné.
	 * Si l'écart est trop grand, on pivote d'abord sur place.
	 */
	private void suivreCap(double cap, double vitesse) {
		double erreur = ecartAngle(cap, odometry.getTheta());
		if (Math.abs(erreur) > 0.5) {
			if (erreur > 0) move(-30, 30);
			else move(30, -30);
		} else {
			double correction = GAIN_CAP * erreur;
			move(vitesse - correction, vitesse + correction);
		}
	}

	/**
	 * @return l'écart entre deux angles, ramené entre -PI et PI
	 * (> 0 : il faut tourner à gauche, < 0 : il faut tourner à droite)
	 */
	private double ecartAngle(double angleVoulu, double angleActuel) {
		double ecart = angleVoulu - angleActuel;
		while (ecart > Math.PI) ecart -= 2 * Math.PI;
		while (ecart < -Math.PI) ecart += 2 * Math.PI;
		return ecart;
	}
	


	/**
	 * Initialisation of the computation of the relative position of the robot
	 */
	private void initLocalisation() {
		step(timeStep);
		odometry.track_start_pos(encoder_unit * leftMotorSensor.getValue(), encoder_unit * rightMotorSensor.getValue());

		// Repère commun : au lieu de partir de (0;0), chaque robot part de sa vraie
		// position dans le monde. Le Supervisor (mode non aléatoire) place toujours
		// le robot n au même endroit : 4 par rangée, espacés de 0.2 m, tous tournés vers +x.
		try {
			numero = Integer.parseInt(getName().substring(5));   // "epuck3" -> 3
		} catch (Exception e) {
			System.err.println("Nom inattendu : " + getName() + " -> numero 0 par defaut");
			numero = 0;
		}
		double xDepart = 0.12 + 0.2 * (numero % 4);
		double yDepart = 0.12 - 0.2 * (numero / 4);

		odometry.setX(xDepart);
		odometry.setY(yDepart);
		odometry.setTheta(0);   // orienté vers +x, comme dans le monde
		System.out.println(getName() + " : depart en (" + xDepart + " ; " + yDepart + ")");
	}
	
	
	/**
	 * To call to compute in real time its own relative position 
	 * @param print : true if the relative position must be printed in the console 
	 */
	protected void localise(boolean print) {
		odometry.track_step_pos(encoder_unit * leftMotorSensor.getValue(), encoder_unit * rightMotorSensor.getValue());
		if(print) {
			Double[] pos=getPosition();
			System.out.println("Position : "+pos[0]+","+pos[1]);
		}
	}

	
	/**
	 * Get the computed relative position of the robot (x;y)
	 * The starting point is always (0;0)
	 * @return
	 */
	protected Double[] getPosition() {
		return new Double[] {odometry.getX(),odometry.getY()};
	}
	
	/**
	 * Move towards a position (xObj;yObj) within the relative coordinate system of the robot
	 * @param xObj
	 * @param yObj
	 * @param left power of the left motor
	 * @param right power of the right motor
	 */
	@SuppressWarnings("unused")
	private void moveTowards(Double xObj, Double yObj, double left, double right) {
		double theta_goal=0;
		double eps=0.05;
		boolean error=false;
		if(Math.abs(odometry.getX() - xObj) < eps) {
			if(Math.abs(odometry.getY() - yObj) < eps) {
				error=true;
				System.err.println("Erreur de localisation : ("+odometry.getX()+","+odometry.getY()+") --> ("+xObj+","+yObj+")");
			}
			else if(odometry.getY()>yObj) {
				theta_goal=3*Math.PI/2;
			}
			else {
				theta_goal=Math.PI/2;
			}

		}
		else if(odometry.getX() > xObj) {
			if(Math.abs(odometry.getY() - yObj) < eps) {
				theta_goal=Math.PI;
			}
			else if(odometry.getY()>yObj) {
				theta_goal=(5*Math.PI/4);
			}
			else {
				theta_goal=3*Math.PI/4;
			}
		}
		else {
			if(Math.abs(odometry.getY() - yObj) < eps) {
				theta_goal=0;
			}
			else if(odometry.getY()>yObj) {
				theta_goal=(7*Math.PI/4);
			}
			else {
				theta_goal=Math.PI/4;
			}
		}

		if(!error) {
			double mon_theta=odometry.getTheta();

			if(mon_theta > 3 * Math.PI / 2 && theta_goal < Math.PI / 2)
				theta_goal += 2 * Math.PI;
			else if(mon_theta < Math.PI / 2 && theta_goal > 3 * Math.PI / 2)
				mon_theta += 2 * Math.PI;

			if(Math.abs(mon_theta - theta_goal) > eps) {
				if(mon_theta - theta_goal > theta_goal - mon_theta) {				
					move(left,right/2);
				}
				else {								
					move(left/2,right);
				}
			}
			else {
				move(left,right);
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
	 * 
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
	
	/**
	 * 
	 * @param robot another robot detected by the Camera
	 * @return true if this robot has his LED "led8" on, false otherwise
	 */
	@SuppressWarnings("unused")
	private boolean isLightON(CameraRecognitionObject robot) {
		int[] image=camera.getImage();
		boolean detected=false;

		int[] position=robot.getPositionOnImage();
		int width=robot.getSizeOnImage()[0];
		int height=robot.getSizeOnImage()[1];

		int startx=position[0] - (width + 1)/2;
		int starty=position[1] - (height + 1)/2;

		for (int i = 0; i < width; i++) {
			for(int j=0;j< height;j++) {
				int pixel=image[(startx+i)+(camera.getWidth() * (starty+j))];
				if(Camera.pixelGetRed(pixel) >= 254 && 	Camera.pixelGetGreen(pixel) >= 254 && Camera.pixelGetBlue(pixel) < 200) {
					if (detected) return true;
					else detected=true;					
				}
			}
		}
		return false;

	}

	/**
	 * Allows to send a message at all the other robots
	 * @param message
	 */
	protected void broadcastMessage(String message) {
		emitter.send(message.getBytes());
	}

	/**
	 * Check if a message has been received, and flush the pile
	 * @return null if there is no message, a String otherwise
	 */
	protected String checkMailBox() {
		while(receiver.getQueueLength() > 0) {
			byte[] message=receiver.getData();
			receiver.nextPacket();
			if(message != null) {
				return new String(message);	
			}
			else return null;
		}
		return null;
	}


	public static void main(String[] args) {
		AutonomyThree controller = new AutonomyThree();
		controller.run();
	}
	

	/**
	 * Do NOT modify
	 * Private class providing tools to compute a relative position for the robot
	 */
	private class Odometry{
		private double wheel_distance;
		private double wheel_conversion_left;
		private double wheel_conversion_right;
		private double pos_left_prev;
		private double pos_right_prev;
		private double x;
		private double y;
		private double theta;

		private double increments_per_tour = 1000.0;   // from e-puck.org
		private double axis_wheel_ratio = 1.4134;      // from e-puck.org
		private double wheel_diameter_left = 0.0416;   // from e-puck.org
		private double wheel_diameter_right = 0.0416;  // from e-puck.org
		private double scaling_factor = 0.976;         // default is 1

		public Odometry() {
			// TODO Auto-generated constructor stub
		}

		public int track_start_pos(double pos_left, double pos_right) {
			x=0;
			y=0;
			theta =0;

			pos_left_prev=pos_left;
			pos_right_prev=pos_right;

			wheel_distance = axis_wheel_ratio * scaling_factor * (wheel_diameter_left + wheel_diameter_right) / 2;
			wheel_conversion_left = wheel_diameter_left * scaling_factor * Math.PI / increments_per_tour;
			wheel_conversion_right = wheel_diameter_right * scaling_factor * Math.PI / increments_per_tour;

			return 1;
		}

		public void track_step_pos(double pos_left, double pos_right) {
			double delta_pos_left, delta_pos_right;
			double delta_left, delta_right, delta_theta, theta2;
			double delta_x, delta_y;

			delta_pos_left = pos_left - pos_left_prev;
			delta_pos_right = pos_right - pos_right_prev;
			delta_left = delta_pos_left * wheel_conversion_left;
			delta_right = delta_pos_right * wheel_conversion_right;
			delta_theta = (delta_right - delta_left) / wheel_distance;
			theta2 = theta + delta_theta * 0.5;
			delta_x = (delta_left + delta_right) * 0.5 * Math.cos(theta2);
			delta_y = (delta_left + delta_right) * 0.5 * Math.sin(theta2);

			x += delta_x;
			y += delta_y;
			theta += delta_theta;

			if(theta < 0)
				theta +=2 * Math.PI;
			if(theta > 2 * Math.PI)
				theta -=2 * Math.PI;

			pos_left_prev = pos_left;
			pos_right_prev = pos_right;
		}

		public double getX() {
			return x;
		}

		public void setX(double x) {
			this.x = x;
		}

		public double getY() {
			return y;
		}

		public void setY(double y) {
			this.y = y;
		}

		public double getTheta() {
			return theta;
		}

		public void setTheta(double theta) {
			this.theta = theta;
		}
	}
}