import math


class Vector3:
    """
    A class to represent a 3D vector with x, y, and z components.

    This class supports common vector operations like addition, subtraction,
    scalar multiplication, dot product, cross product, and normalization.
    """

    def __init__(self, x=0.0, y=0.0, z=0.0):
        """
        Initializes the Vector3 with specified x, y, and z components.

        Args:
            x (float): The x-component of the vector. Defaults to 0.0.
            y (float): The y-component of the vector. Defaults to 0.0.
            z (float): The z-component of the vector. Defaults to 0.0.
        """
        self.x = float(x)
        self.y = float(y)
        self.z = float(z)

    def __repr__(self):
        """
        Provides a developer-friendly string representation of the vector.
        """
        return f"Vector3({self.x}, {self.y}, {self.z})"

    def __str__(self):
        """
        Provides a human-readable string representation of the vector.
        """
        return f"({self.x}, {self.y}, {self.z})"

    def __eq__(self, other):
        """
        Compares two vectors for equality.
        """
        if isinstance(other, Vector3):
            return self.x == other.x and self.y == other.y and self.z == other.z
        return False

    def __add__(self, other):
        """
        Adds two vectors together.

        Returns a new Vector3 object.
        """
        return Vector3(self.x + other.x, self.y + other.y, self.z + other.z)

    def __sub__(self, other):
        """
        Subtracts one vector from another.

        Returns a new Vector3 object.
        """
        return Vector3(self.x - other.x, self.y - other.y, self.z - other.z)

    def __mul__(self, scalar):
        """
        Multiplies the vector by a scalar value.

        Returns a new Vector3 object.
        """
        return Vector3(self.x * scalar, self.y * scalar, self.z * scalar)

    def __rmul__(self, scalar):
        """
        Handles scalar multiplication where the scalar is on the left (e.g., 5 * v).
        """
        return self.__mul__(scalar)

    def __truediv__(self, scalar):
        """
        Divides the vector by a scalar value.

        Returns a new Vector3 object.
        """
        if scalar == 0:
            raise ValueError("Cannot divide by zero.")
        return Vector3(self.x / scalar, self.y / scalar, self.z / scalar)

    def magnitude(self):
        """
        Calculates the magnitude (length) of the vector.
        """
        return math.sqrt(self.x**2 + self.y**2 + self.z**2)

    def dot(self, other):
        """
        Calculates the dot product of two vectors.
        """
        return (self.x * other.x) + (self.y * other.y) + (self.z * other.z)

    def cross(self, other):
        """
        Calculates the cross product of two vectors.

        Returns a new Vector3 object.
        """
        return Vector3(
            (self.y * other.z) - (self.z * other.y),
            (self.z * other.x) - (self.x * other.z),
            (self.x * other.y) - (self.y * other.x)
        )

    def normalize(self):
        """
        Returns a new unit vector (magnitude of 1) in the same direction.
        """
        magnitude = self.magnitude()
        if magnitude == 0:
            return Vector3(0, 0, 0)
        return self / magnitude


# --- Example Usage ---
if __name__ == "__main__":
    v1 = Vector3(1, 2, 3)
    v2 = Vector3(4, 5, 6)

    print(f"Vector 1: {v1}")
    print(f"Vector 2: {v2}")

    # Addition and Subtraction
    v3 = v1 + v2
    print(f"v1 + v2 = {v3}")

    v4 = v2 - v1
    print(f"v2 - v1 = {v4}")

    # Scalar Multiplication and Division
    v5 = v1 * 2
    print(f"v1 * 2 = {v5}")

    v6 = v2 / 2
    print(f"v2 / 2 = {v6}")

    # Dot Product
    dot_product = v1.dot(v2)
    print(f"Dot product of v1 and v2: {dot_product}")

    # Cross Product
    cross_product = v1.cross(v2)
    print(f"Cross product of v1 and v2: {cross_product}")

    # Magnitude and Normalization
    print(f"Magnitude of v1: {v1.magnitude()}")

    normalized_v1 = v1.normalize()
    print(f"Normalized v1: {normalized_v1}")
    print(f"Magnitude of normalized v1: {normalized_v1.magnitude()}")
