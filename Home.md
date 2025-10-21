# Anotaciones
## Esfuerzos a Realizar
### Esfuerzos

- Fuerza en Z: Si todas las fuerzas son iguales, los momentos se cancelan y solo hay fuerza en Z.

<img width="200" height="200" alt="ChatGPT Image 30 sept 2025, 15_41_22" src="https://github.com/user-attachments/assets/104ff029-114d-4e7a-95bb-9f60885af6c5" />

- Momento en Z (yaw): Si 2 hélices de un mismo

- Momento en X (roll):

- Momento en Y (pitch):

### Motores
Hablaremos de la proporcionalidad entre cada motor y el esfuerzo que realiza. Para aplicar F_z deberemos aumentar cada motor. Para aplicar M_z, debemos aumentar los 2 motores que giran en sentido antihorario y disminuir los 2 motores que giran en sentido horario. Para aplicar M_x, debemos aumentar los 2 motores de la izquierda y disminuir los dos de la derecha. Para aplicar M_y, debemos aumentar los 2 motores traseros y disminuir los 2 motores delanteros.

- Motor Frontal Derecho: F_z + M_z - M_x - M_y
- Motor Frontal Izquierdo: F_z - M_z + M_x - M_y
- Motor Trasero Derecho: F_z - M_z - M_x + M_y
- Motor Trasero Izquierdo: F_z + M_z + M_x + M_y




## Fórmulas
- Matriz de Rotación

X  Y Z

0 -1 0

1  0 0

0  0 1

X: Se convierte en +Y

Y: Se convierte en -X

Z: Se convierte en +Z

- Fuerza en el Sistema Global (F, x, x_d, xdot, xdot_d, a_d y g son vectores de 3D)

F = -kp * e_p - kv * e_v + m * (a_d + g) 

e_p = x - x_d

e_v = xdot - xdot_d

T = mod(F)

- Obtener R_d (El vector Z del dron es donde se aplicará la fuerza).

Rz_d = F/mod(F)

a_yaw = [cos(yaw_d), sin(yaw_d), 0]^T

Ry_d = (Rz_d x a_yaw)/mod(Rz_d x a_yaw)

Rx_d = Ry_d x Rz_d

R_d = [Rx_d, Ry_d, Rz_d]

- Obtener Rdot_d (derivada de R_d) y Rddot_d

<img width="829" height="603" alt="image" src="https://github.com/user-attachments/assets/a70b026e-4d24-43b5-87a9-8c7f03cb28e5" />

- Obtener e_R

R_d^T * R = R_e = I + phi^

R^T * R_d = R_e^T = I - phi^

R_e - R_e^T = 2*phi^

phi = e_R = vee(R_d^T * R - R^T * R_d)/2

- Obtener e_w

<img width="660" height="366" alt="image" src="https://github.com/user-attachments/assets/3036036b-48d3-4502-898f-253180cba110" />





Quiero ahora un nodo que se subscriba a /R_desired y a /ground_truth/vel

La velocidad angular obtenida es respecto al sistema inercial. Para aplicar "w_b" en la fórmula, hay que pasarla al marco del dron.

Invéntate una matriz de inercia J la cual se pueda modificar como parámetro.




