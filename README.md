# Position and orientation control of a 7-DOF KUKA arm

[English](#english) | [Français](#français)

## English

School project, November 2025 to January 2026 (4th year of engineering school, MEA).

Inverse kinematics of a redundant 7-axis KUKA LWR arm, controlled in position and orientation, with joint-limit avoidance in the null space of the Jacobian. The controller is written in Julia and drives the robot in CoppeliaSim (KUKA LBR4+ model) through the legacy remote API. A MATLAB version of the forward model and the Jacobian is also included.

### Objectives

- Model the KUKA LWR with modified Denavit-Hartenberg parameters (forward model, Jacobian, centre of mass).
- Reach a target pose (position and orientation) with an iterative inverse kinematics scheme.
- Use the redundancy of the 7th axis to keep the joints away from their limits, without disturbing the end-effector task.
- Compare the behaviour with and without the null-space term.

### Method

At each iteration the controller computes the pose error `e = [p_d - p ; e_R]`, where `e_R` is the orientation error between the desired and current rotation matrices, and updates the joints with:

```
dq = J+ K e + (I - J+ J) alpha grad(phi)
J+ = J' (J J' + lambda^2 I)^-1        (damped least squares)
```

- `K = diag(kp, kp, kp, ko, ko, ko)` weights position and orientation.
- `phi` is a joint-limit criterion; its gradient is projected in the null space of `J`, so it only uses the redundant degree of freedom.
- The damping `lambda` keeps the inverse well conditioned near singularities.

The script runs the inverse kinematics twice (`alpha = 0` and `alpha > 0`), animates both solutions in CoppeliaSim, then plots the joint trajectories, the Cartesian path of the end effector and the norm of the null-space term.

### Repository layout

| Path | Content |
|---|---|
| `julia/lib-robotique.jl` | DH model of the KUKA LWR, forward model, Jacobian, centre of mass, rotations, joint-limit gradient, orientation error |
| `julia/inverse_kinematics_nullspace.jl` | Inverse kinematics with null-space joint-limit avoidance, animation in CoppeliaSim and plots |
| `julia/lib-CSim.jl` | CoppeliaSim remote API wrapper provided with the course |
| `matlab/` | Forward model and Jacobian in MATLAB (`main.m`) |

### Running it

1. Open a scene containing the KUKA LBR4+ in CoppeliaSim and start the simulation (remote API server on port 5555).
2. Put `remoteApi.dll` or `remoteApi.so` (from `programming/legacyRemoteApi` in CoppeliaSim) in `julia/`, or set the `PATHCSIM` environment variable to its folder.
3. Install the Julia package `Plots`, then run:

```
julia julia/inverse_kinematics_nullspace.jl
```

Tools: Julia, MATLAB, CoppeliaSim.

---

## Français

Projet d'école, novembre 2025 à janvier 2026 (4e année d'école d'ingénieur, MEA).

Modèle cinématique inverse d'un bras KUKA LWR 7 axes (redondant), commandé en position et en orientation, avec évitement des butées articulaires dans le noyau de la jacobienne. La commande est écrite en Julia et pilote le robot dans CoppeliaSim (modèle KUKA LBR4+) via l'API distante. Une version MATLAB du MGD et de la jacobienne est aussi fournie.

### Objectifs

- Modéliser le KUKA LWR avec les paramètres de Denavit-Hartenberg modifiés (MGD, jacobienne, centre de masse).
- Atteindre une pose cible (position et orientation) par un schéma itératif de cinématique inverse.
- Exploiter la redondance du 7e axe pour éloigner les articulations de leurs butées, sans perturber la tâche de l'effecteur.
- Comparer le comportement avec et sans le terme de noyau.

### Méthode

À chaque itération, la commande calcule l'erreur de pose `e = [p_d - p ; e_R]`, où `e_R` est l'erreur d'orientation entre la matrice de rotation désirée et la matrice courante, puis met à jour les articulations :

```
dq = J+ K e + (I - J+ J) alpha grad(phi)
J+ = J' (J J' + lambda^2 I)^-1        (moindres carrés amortis)
```

- `K = diag(kp, kp, kp, ko, ko, ko)` pondère la position et l'orientation.
- `phi` est un critère d'éloignement des butées ; son gradient est projeté dans le noyau de `J` et n'agit donc que sur le degré de liberté redondant.
- L'amortissement `lambda` garde l'inverse bien conditionnée près des singularités.

Le script résout la cinématique inverse deux fois (`alpha = 0` puis `alpha > 0`), anime les deux solutions dans CoppeliaSim, puis trace les trajectoires articulaires, la trajectoire cartésienne de l'effecteur et la norme du terme de noyau.

### Organisation

| Chemin | Contenu |
|---|---|
| `julia/lib-robotique.jl` | Modèle DH du KUKA LWR, MGD, jacobienne, centre de masse, rotations, gradient du critère de butées, erreur d'orientation |
| `julia/inverse_kinematics_nullspace.jl` | Cinématique inverse avec évitement des butées, animation dans CoppeliaSim et courbes |
| `julia/lib-CSim.jl` | Interface avec l'API distante de CoppeliaSim fournie dans le cadre du cours |
| `matlab/` | MGD et jacobienne sous MATLAB (`main.m`) |

### Lancer le projet

1. Ouvrir une scène contenant le KUKA LBR4+ dans CoppeliaSim et lancer la simulation (serveur API distante sur le port 5555).
2. Placer `remoteApi.dll` ou `remoteApi.so` (dossier `programming/legacyRemoteApi` de CoppeliaSim) dans `julia/`, ou définir la variable d'environnement `PATHCSIM`.
3. Installer le paquet Julia `Plots`, puis lancer `julia julia/inverse_kinematics_nullspace.jl`.

Outils : Julia, MATLAB, CoppeliaSim.
