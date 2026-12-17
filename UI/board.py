import copy

class Board:
    def __init__(self, size=10):
        self.size = size
        self.matrix=[]
        self.board_reset()

    def board_reset(self):
        # begin opstelling van het bord
        self.matrix = [[0 for _ in range(self.size)] for _ in range(self.size)] # bord leeg maken
        for r in range(self.size):
            for c in range(self.size):
                # Stukken staan alleen op donkere vakken ((r + c) % 2 == 1)
                if (r + c) % 2 == 1: # contorleren of het vak oneven (donker) is
                    if r < 4:
                        self.matrix[r][c] = -1  # AI / Zwart
                    elif r > self.size - 5:
                        self.matrix[r][c] = 1   # Speler / Wit

    def get_piece(self, row, col):
        # waarde terug geven van een vak terug
        return self.matrix[row][col]

    def piece_move(self, from_pos, to_pos):
        # Verplaatst een stuk intern van start- naar doelpositie.
        r1, c1 = from_pos
        r2, c2 = to_pos

        piece  = self.matrix[r1][c1]
        self.matrix[r1][c1] = 0
        self.matrix[r2][c2] = piece

        # Controleer of het stuk een koning moet worden
        if piece == 1 and r2 == 0:
            self.matrix[r2][c2] = 2  # Wit wordt koning
        elif piece == -1 and r2 == self.size - 1:
            self.matrix[r2][c2] = -2  # Zwart wordt koning

    def remove_piece(self, pos):
        # Verwijdert een stuk van het bord
        r, c = pos
        self.matrix[r][c] = 0

    def clone(self):
        # Maakt een diepe kopie van het bord
        new_board = Board(self.size)
        new_board.matrix = copy.deepcopy(self.matrix)
        return new_board
        
