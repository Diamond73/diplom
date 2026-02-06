import sys
import numpy as np
from math import pi, sin, cos, atan2, sqrt, acos, asin
import roboticstoolbox as rtb
from roboticstoolbox.backends.PyPlot import PyPlot
from roboticstoolbox import ET
from spatialmath import SE3
import matplotlib.pyplot as plt
from pynput import keyboard
from math import degrees
from scipy.spatial.transform import Rotation

# ==================== СОЗДАНИЕ РОБОТА ====================
class manipulation_robot:
    def __init__(self, size):
        self.__size = size
        self.__robot = self.__create_3dof(self.__size)
        self.__pos_part_of_robot = self.__create_part()
        self.__T = self.__robot.fkine(self.__robot.q)
        self.__pos = self.__T.t
        self.__rpy = np.array([0, 0, 0])
        self.__orientation = self.__T.R
        self.__env = self.__env_init()
        self.set_q([0,0,0,0,0,0])
        print(f"size = {self.__size}")

    def __create_3dof(self, size):
        ets = (  
            ET.Rz() * ET.tz(size[0]) *     
            ET.Ry() * ET.tx(size[1]) *       
            ET.Ry() * ET.tx(size[2]) *
            ET.Rx() * ET.tx(size[3]) *
            ET.Ry() * ET.tx(size[4]) *
            ET.Rx() * ET.tx(size[5])
        )  
        robot = rtb.Robot(ets, name="6DOF Robot")  
        return robot

    def __create_part(self):
        ets = (  
            ET.Rz() * ET.tz(self.__size[0]) *     
            ET.Ry() * ET.tx(self.__size[1]) *       
            ET.Ry() * ET.tx(self.__size[2]+self.__size[3]) 
        )  
        robot = rtb.Robot(ets, name="pos part")  
        return robot

    def __env_init(self):
        env = PyPlot()
        env.launch()
        env.add(self.__robot)
        return env

    def get_pos(self):
        return self.__pos.copy()
    def get_orientation(self):
        return self.__orientation.copy()
    def get_size(self):
        return self.__size.copy()
    def get_q(self):
        return self.__robot.q.copy()

    def set_q(self, q):
        self.__robot.q = q.copy()
        self.__sol = self.__robot.fkine(q)
        self.__pos = self.__sol.t
        self.__orientation = self.__sol.R
        self.__rpy = self.__matrix_to_rpy_zyx(self.__orientation)
        self.__env.step()


    def get_current_matrix(self):
        return self.__sol
    def get_fkine_matrix(self, q):
        return self.__pos_part_of_robot.fkine(q)

    def __matrix_to_rpy_zyx(self, R):
        """
        Преобразование матрицы вращения в углы RPY (ZYX)
        R: матрица 3x3
        Возвращает: [roll, pitch, yaw] в радианах
        """
        # Проверка сингулярности (pitch = ±90°)
        if abs(R[2, 0]) < 0.999999:
            # Несингулярный случай
            roll = atan2(R[2, 1], R[2, 2])    # φ (вращение вокруг X)
            pitch = asin(-R[2, 0])           # θ (вращение вокруг Y)
            yaw = atan2(R[1, 0], R[0, 0])    # ψ (вращение вокруг Z)
        else:
            # Сингулярный случай (gimbal lock)
            yaw = 0.0  # произвольное значение
            if R[2, 0] < 0:  # pitch = 90°
                pitch = pi/2
                roll = atan2(R[0, 1], R[0, 2])
            else:  # pitch = -90°
                pitch = -pi/2
                roll = -atan2(R[0, 1], R[0, 2])
        
        return np.array([roll, pitch, yaw])

    def get_rpy(self):
        return self.__rpy.copy()

    def get_iksol(self, target):
        sol = self.__robot.ikine_LM(target, q0=self.__robot.q, mask=[1, 1, 1, 1, 1, 1])
        return sol.q

    def get_fkine_sol(self, q):
        return self.__robot.fkine(q)


# ==================== МИНИМАЛИСТИЧНЫЙ КОНТРОЛЛЕР ====================

class RobotController:
    def __init__(self, manipulation_robot):
        self.__robot = manipulation_robot
        self.__d5 = (manipulation_robot.get_size())[4]
        self.__d4 = (manipulation_robot.get_size())[3]
        self.__d3 = (manipulation_robot.get_size())[2]
        self.__d2 = (manipulation_robot.get_size())[1]
        self.__d1 = (manipulation_robot.get_size())[0]
        # Параметры
        self.pos_step = 0.01  # Маленький шаг для точности
        self.rot_step = 0.05
        self.keys = set()
        
        print(f"✓ Робот инициализирован")
        print(f"  Начальная позиция: {self.__robot.get_pos()}")
        print(f"  Углы:\n {self.__robot.get_orientation()}")
        

    def on_press(self, key):
        try: 
            self.keys.add(key.char)
        except AttributeError: 
            pass
    
    def on_release(self, key):
        try: 
            self.keys.discard(key.char)
        except AttributeError: 
            pass
        if key == keyboard.Key.esc:
            return False

#    def __inverse_kinematic_solver(self, pos, orientation, old_q, old_orientation):
    def __inverse_kinematic_solver(self, T, old_q, old_orientation):
        pos = np.array([T[0, 3], T[1, 3], T[2, 3]])
        
        orientation = np.array([
            [T[0, 0], T[0, 1], T[0, 2]],
            [T[1, 0], T[1, 1], T[1, 2]],
            [T[2, 0], T[2, 1], T[2, 2]]
        ])
        
        new_q = [0, 0, 0, 0, 0, 0]
        pos_of_grap = pos - self.__d5 * (orientation @ np.array([1, 0, 0]))
        #print(f"pos of grap {pos_of_grap}")

        # Вычисление первых трёх координат (θ1, θ2, θ3)
        if pos_of_grap[0]==0: 
            new_q[0] = 0
        else: 
            new_q[0] = atan2(pos_of_grap[1], pos_of_grap[0]) 

        h = self.__d1 - pos_of_grap[2]
        r = pos_of_grap[0]**2 + pos_of_grap[1]**2 + h**2
        
        new_q[2] = acos((-self.__d2**2 - (self.__d3 + self.__d4)**2 + r) / (2 * self.__d2 * (self.__d3 + self.__d4)))
        if old_q[2] < 0: 
            new_q[2] = -new_q[2]

        psi = atan2(h, sqrt(pos_of_grap[0]**2 + pos_of_grap[1]**2))
        betta = acos((r + self.__d2**2 - (self.__d3 + self.__d4)**2) / (2 * sqrt(r) * self.__d2))
        
        if new_q[2] < 0: 
            new_q[1] = (psi + betta)
        else: 
            new_q[1] = (psi - betta)

        matrix03 = self.__robot.get_fkine_matrix(new_q[:3])
        #print(f"matrix03 = {matrix03}")
        
        # Вычисление матрицы R36: R36 = R03^T * R06
        matrix36 = matrix03.R.T @ orientation
        #print(f"matrix36 = \n{matrix36}")
        
        # Элементы матрицы R36
        r11, r12, r13 = matrix36[0, 0], matrix36[0, 1], matrix36[0, 2]
        r21, r22, r23 = matrix36[1, 0], matrix36[1, 1], matrix36[1, 2]
        r31, r32, r33 = matrix36[2, 0], matrix36[2, 1], matrix36[2, 2]
        
        # РЕШЕНИЕ ДЛЯ X-Y-X ПОСЛЕДОВАТЕЛЬНОСТИ (оси 4,5,6)
        
        # Проверяем, не сингулярный ли случай (θ5 = 0 или π)
        if abs(r11) < 1.0 - 1e-6:
            # Несингулярный случай (θ5 ≠ 0 и ≠ π)
            
            # Два возможных решения для θ5
            theta5_1 = acos(r11)  # θ5 в [0, π]
            theta5_2 = -theta5_1  # θ5 в [-π, 0]
            
            # Пробуем оба решения, выбираем ближе к старому
            solutions = []
            for theta5 in [theta5_1, theta5_2]:
                s5 = sin(theta5)
                
                if abs(s5) > 1e-6:
                    # Вычисляем θ6
                    theta6 = atan2(r12 / s5, r13 / s5)
                    
                    # Вычисляем θ4
                    theta4 = atan2(r21 / s5, -r31 / s5)
                    
                    # Проверяем, насколько близко к старому решению
                    diff = (abs(self.__normalize_angle(theta4 - old_q[3])) +
                        abs(self.__normalize_angle(theta5 - old_q[4])) +
                        abs(self.__normalize_angle(theta6 - old_q[5])))
                    
                    solutions.append((diff, theta4, theta5, theta6))
            
            if solutions:
                # Выбираем решение с минимальной разницей
                solutions.sort(key=lambda x: x[0])
                _, theta4, theta5, theta6 = solutions[0]
            else:
                # Если не нашли, используем стандартное
                theta5 = theta5_1
                s5 = sin(theta5)
                theta6 = atan2(r12 / s5, r13 / s5)
                theta4 = atan2(r21 / s5, -r31 / s5)
                
        else:
            # Сингулярный случай (θ5 = 0 или π)
            if r11 > 0.999:  # θ5 = 0
                theta5 = 0
                # В сингулярном случае: θ4 + θ6 = atan2(r32, r22)
                # Выбираем θ4 = старый θ4
                theta4 = old_q[3]
                sum_angle = atan2(r32, r22)
                theta6 = self.__normalize_angle(sum_angle - theta4)
            else:  # θ5 = π
                theta5 = pi
                # В сингулярном случае: θ4 - θ6 = atan2(-r32, r22)
                theta4 = old_q[3]
                diff_angle = atan2(-r32, r22)
                theta6 = self.__normalize_angle(theta4 - diff_angle)
        
        # Нормализация углов в диапазон [-π, π]
        new_q[3] = self.__normalize_angle(theta4)
        new_q[4] = self.__normalize_angle(theta5)
        new_q[5] = self.__normalize_angle(theta6)
        
        # Отладочный вывод
        # print(f"\nОриентационные углы (X-Y-X):")
        # print(f"theta4 (X): {degrees(new_q[3]):.2f}°")
        # print(f"theta5 (Y): {degrees(new_q[4]):.2f}°")
        # print(f"theta6 (X): {degrees(new_q[5]):.2f}°")
        
        return new_q, True

    def __normalize_angle(self, angle):
        """Нормализация угла в диапазон [-π, π]"""
        while angle > pi:
            angle -= 2*pi
        while angle < -pi:
            angle += 2*pi
        return angle

    def __get_transform_matrix(self, pos, orientation):
        """
        Создает матрицу desired из вектора положения и матрицы вращения
        """
        T = np.eye(4)
        T[:3, :3] = orientation      # ориентация
        T[:3, 3] = pos       # положение

        return T

    
    def update_robot(self):
        """Обновление состояния"""
        moved = False
        
        # СОЗДАЕМ НОВУЮ ЦЕЛЕВУЮ ПОЗИЦИЮ на основе текущей
        #target_pos = self.__robot.get_pos()
        target_pos = [0,0,0]
        #target_rpy = self.__robot.get_rpy()
        target_rpy = [0,0,0]
        # Движение по позиции
        if 'w' in self.keys:  # X+
            target_pos[0] += self.pos_step
            moved = True
        if 's' in self.keys:  # X-
            target_pos[0] -= self.pos_step
            moved = True
        if 'a' in self.keys:  # Y+
            target_pos[1] += self.pos_step
            moved = True
        if 'd' in self.keys:  # Y-
            target_pos[1] -= self.pos_step
            moved = True
        if 'z' in self.keys:  # Z+
            target_pos[2] += self.pos_step
            moved = True
        if 'c' in self.keys:  # Z-
            target_pos[2] -= self.pos_step
            moved = True
        
        if 'r' in self.keys:
            target_rpy[0] += self.rot_step
            moved = True
        if 't' in self.keys:
            target_rpy[0] -= self.rot_step
            moved = True
        if 'g' in self.keys:
            target_rpy[1] += self.rot_step
            moved = True
        if 'h' in self.keys:
            target_rpy[1] -= self.rot_step
            moved = True
        if 'n' in self.keys:
            target_rpy[2] += self.rot_step
            moved = True
        if 'm' in self.keys:
            target_rpy[2] -= self.rot_step
            moved = True

        if moved:
            euler_sequence = 'zyx'

            R_target = Rotation.from_rotvec(target_rpy).as_matrix()


            T_e_desired = self.__get_transform_matrix(target_pos, R_target)
            curr = self.__robot.get_current_matrix()
            T_target  = curr * T_e_desired
            #print(f"curr = \n {curr}\n, T_e_desired = \n{T_e_desired}\n T_target = \n {T_target} ")
            new_q, result = self.__inverse_kinematic_solver(T_target, self.__robot.get_q(), self.__robot.get_orientation())
            test_q = self.__robot.get_iksol(T_target)
            pos = np.array([T_target[0, 3], T_target[1, 3], T_target[2, 3]])
            orientation = np.array([
                [T_target[0, 0], T_target[0, 1], T_target[0, 2]],
                [T_target[1, 0], T_target[1, 1], T_target[1, 2]],
                [T_target[2, 0], T_target[2, 1], T_target[2, 2]]
            ])
            self.__robot.set_q(new_q)
            print(self.__robot.get_pos())
        return True

    def start(self):
        """Запуск"""
        print("\n" + "="*50)
        print("🤖 УПРАВЛЕНИЕ РОБОТОМ (МИНИМАЛИСТИЧНАЯ ВЕРСИЯ)")
        print("="*50)
        print("🎮 ДВИЖЕНИЕ ПО ПОЗИЦИИ:")
        print("  W - X+ (вперед)")
        print("  S - X- (назад)")
        print("  A - Y+ (влево)")
        print("  D - Y- (вправо)")
        print("  Z - Z+ (вверх)")
        print("  C - Z- (вниз)")
        print("\n📊 ИНФОРМАЦИЯ:")
        print("  ESC - выход")
        print("="*50)
        print(f"\n⚠ ВНИМАНИЕ: Рабочая зона ограничена!")
        print("\n✅ Готов к управлению...")
        
        self.keys = set()
        
        with keyboard.Listener(on_press=self.on_press, on_release=self.on_release) as listener:
            while listener.running:
                self.update_robot()
                plt.pause(0.1)

# ==================== ЗАПУСК ====================

if __name__ == "__main__":
    plt.rcParams['keymap.save'] = ['ctrl+s']
    plt.rcParams['keymap.quit'] = ['ctrl+q']

    print("START")

    robot = manipulation_robot([0.3, 0.25, 0.2, 0.1, 0.1,0])
    controller = RobotController(robot)
    controller.start()
    print("\n✅ Программа завершена")
    plt.close('all')
