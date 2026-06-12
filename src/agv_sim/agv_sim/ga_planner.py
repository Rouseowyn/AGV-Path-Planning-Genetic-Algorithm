#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
import random
from std_msgs.msg import String

class GAPlanner(Node):

    def __init__(self):
        super().__init__('ga_planner')

        # ================= MAP =================
        # Peta: 10 baris x 6 kolom (50 cm/grid)
        self.grid_map = [
            [0,0,0,0,0,0],
            [0,1,0,1,0,1],
            [0,0,0,0,0,0],
            [0,1,0,1,0,1],
            [0,0,0,0,0,0],
            [0,1,0,1,0,1],
            [0,1,0,1,0,1],
            [0,0,0,0,0,0],
            [0,1,0,1,0,1],
            [0,0,0,0,0,0],
        ]

        self.WIDTH = len(self.grid_map[0])
        self.HEIGHT = len(self.grid_map)

        self.START = (0,0)
        self.GOAL = (5,9)

        # ================= GA PARAM =================
        self.POP_SIZE = 200
        self.GEN_LENGTH = 40
        self.GENERATIONS = 300
        self.MUTATION_RATE = 0.1
        self.DIRECTIONS = ['U','D','L','R']

        # ================= ROS PUB =================
        self.publisher = self.create_publisher(String, 'ga_path', 10)

        path = self.genetic_algorithm()
        self.publish_path(path)


    # ================= MENGHILANGKAN DUPLIKASI =================
    def remove_duplicates(self, path):

        new_path = [path[0]]

        for p in path[1:]:
            if p != new_path[-1]:
                new_path.append(p)

        return new_path


    # ================= GA FUNCTIONS =================

    def create_individual(self):
        return [random.choice(self.DIRECTIONS) for _ in range(self.GEN_LENGTH)]


    def is_valid(self, x, y):
        return 0 <= x < self.WIDTH and 0 <= y < self.HEIGHT and self.grid_map[y][x] == 0


    def decode_path(self, individual):
        x, y = self.START
        path = [self.START]

        for move in individual:

            nx, ny = x, y

            if move == 'U': ny -= 1
            elif move == 'D': ny += 1
            elif move == 'L': nx -= 1
            elif move == 'R': nx += 1

            if self.is_valid(nx, ny):
                x, y = nx, ny

            path.append((x, y))

            if (x,y) == self.GOAL:
                break

        return path


    def path_length(self, path):
        steps = 0
        for i in range(1, len(path)):
            if path[i] != path[i-1]:
                steps += 1
        return steps


    def fitness(self, individual):
        path = self.decode_path(individual)
        end = path[-1]

        if end == self.GOAL:
            return 1000 / (self.path_length(path) + 0.01)
        else:
            dist = abs(end[0] - self.GOAL[0]) + abs(end[1] - self.GOAL[1])
            return 1 / (dist + 1)


    def selection(self, pop):
        return max(random.sample(pop, 5), key=self.fitness)


    def crossover(self, p1, p2):
        point = random.randint(1, self.GEN_LENGTH - 1)
        return p1[:point] + p2[point:]


    def mutate(self, ind):
        return [
            gene if random.random() > self.MUTATION_RATE else random.choice(self.DIRECTIONS)
            for gene in ind
        ]


    def genetic_algorithm(self):

        population = [self.create_individual() for _ in range(self.POP_SIZE)]

        best_overall = None
        best_score = 0

        for gen in range(self.GENERATIONS):

            population = sorted(population, key=self.fitness, reverse=True)

            elite = population[0]

            if self.fitness(elite) > best_score:
                best_score = self.fitness(elite)
                best_overall = elite

            new_pop = [elite]

            while len(new_pop) < self.POP_SIZE:
                p1 = self.selection(population)
                p2 = self.selection(population)
                child = self.crossover(p1, p2)
                child = self.mutate(child)
                new_pop.append(child)

            population = new_pop

        # 🔥 PERBAIKAN DI SINI
        raw_path = self.decode_path(best_overall)
        best_path = self.remove_duplicates(raw_path)

        self.get_logger().info(f"Best path (clean): {best_path}")

        return best_path


    # ================= PUBLISH =================

    def publish_path(self, path):

        msg = String()
        msg.data = str(path)

        self.publisher.publish(msg)

        self.get_logger().info("Path published to /ga_path")


# ================= MAIN =================

def main():
    rclpy.init()
    node = GAPlanner()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()