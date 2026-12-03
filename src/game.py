from draughts import Board as DraughtsBoard, WHITE, BLACK

class CheckerGame:
    def __init__(self, my_board):
        self.my_board = my_board
        self.size = my_board.size
        self.variant = "international" if self.size == 10 else "standard"
        self.rules_engine = DraughtsBoard(variant=self.variant)
        # Synchroniseer direct de beginopstelling
        self.sync_to_board()

    def row_col_to_pos(self, row, col):
        # Converteert rij en kolom vanop de gui naar een positie in de draughts-bibliotheek (1..50 voor internationaal, 1..32 voor standaard)
        if (row + col) % 2 == 0:
            return None
        return ((row * self.size + col) // 2) + 1

    def pos_to_row_col(self, pos):
        # Converteert een positie in de draughts-bibliotheek naar rij en kolom
        idx = (pos - 1) * 2
        row = idx // self.size
        col = idx % self.size
        if (row + col) % 2 == 0:
            col += 1
        return row, col

    def sync_to_board(self):
        # Overschrijft self.my_board.matrix met de toestand uit pydraughts
        #leegmaken van de matrix van het bord:
        self.my_board.matrix = [[0 for _ in range(self.size)] for _ in range(self.size)]
        #Parse de FEN-string van pydraughts
        fen = self.rules_engine.fen
        parts= fen.split(":")

        for part in parts[1:]:
            if not part:
                continue
            color_prefix = part[0] # wit of zwart
            pieces = part[1:].split(",")

            for piece_str in pieces:
                if not piece_str:
                    continue
                is_king = piece_str.startswith("K")
                pos_str = piece_str[1:] if is_king else piece_str

                try:
                    pos = int(pos_str)
                    r, c = self.pos_to_row_col(pos)
                    val = 2 if is_king else 1
                    self.my_board.matrix[r][c] = val if color_prefix == "W" else -val
                except ValueError:
                    continue  # negeer ongeldige posities
    def execute_move(self, from_rc, to_rc):
        # controleer of de zet geldig is volgens de dam regels is en voer deze uit en update de bord matrix
        from_pos = self.row_col_to_pos(*from_rc)
        to_pos = self.row_col_to_pos(*to_rc)

        if from_pos is None or to_pos is None:
            return False  # Ongeldige zet

        # loop door alle officiële legale zetten
        for move in self.rules_engine.legal_moves():
            if move.steps_move[0] == from_pos and move.steps_move[-1] == to_pos:
                self.rules_engine.push(move) # Voer de zet uit in de spelregels
                self.sync_to_board() # update de bord matrix na de zet
                return True  # Zet uitgevoerd
        return False  # Geen geldige zet gevonden

    def is_game_over(self):
        # Controleer of het spel voorbij is
        return self.rules_engine.is_over()

    def get_winner(self):
        # bepaal de winnaar van het spel (1 voor wit, -1 voor zwart, 0 voor gelijkspel)
        winner = self.rules_engine.winner()
        if winner == WHITE:
            return 1
        elif winner == BLACK:
            return -1
        else:
            return 0

    def reset_game(self):
        # herstart zowel het spel als de spelregels
        self.rules_engine = DraughtsBoard(variant=self.variant)
        self.sync_to_board()
