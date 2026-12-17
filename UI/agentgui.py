import math
from draughts import WHITE, BLACK

class Agent:
    def __init__(self, depth=3):
        # Diepte van de zoekboom voor de minimax-algoritme
        # 3 = snel en responsief, 4 of 5 = langzamer maar betere zetten
        self.depth = depth

    def evaluate_board(self, board):
        # Evalueer de bordpositie voor de AI
        # negatieve score betekent voordeel voor de AI (zwart), positieve score betekent voordeel voor de speler (wit)
        if board.is_over():
            winner = board.winner()
            if winner == BLACK:
                return 100_000 # AI wint
            elif winner == WHITE:
                return -100_000   # Speler wint
            return 0
        score = 0
        fen = board.fen
        parts = fen.split(":")

        #fen uitlezen
        for part in parts[1:]:
            if not part:
                continue
            color = part[0] # wit of zwart
            pieces = part[1:].split(",")

            for p in pieces:
                if not p:
                    continue
                is_king = p.startswith("K")
                pos_str = p[1:] if is_king else p

                try: 
                    pos = int(pos_str)
                except ValueError:
                    continue  # negeer ongeldige posities

                # waardering gewone dam = 100, koning = 300
                piece_value = 300 if is_king else 100

                # Positionele bonus: hoe verder opgerukt, hoe beter
                if not is_king:
                    if color == "B":
                        piece_value += (pos//5)*4
                    else:
                        piece_value += (50 - pos//5)*4

                if color == "B":
                    score += piece_value
                else:
                    score -= piece_value
        return score

    def minimax(self, board, depth, alpha, beta, maximizing_player):
        if depth  == 0 or board.is_over():
            return self.evaluate_board(board), None

        legal_moves = list(board.legal_moves())
        if not legal_moves:
            return self.evaluate_board(board), None

        best_move = None

        if maximizing_player:
            max_eval = -math.inf
            for move in legal_moves:
                board.push(move) # simuleer de zet
                eval, _ = self.minimax(board, depth - 1, alpha, beta, False)
                board.pop() # undo move'

                if eval > max_eval:
                    max_eval = eval
                    best_move = move

                alpha = max(alpha, eval)
                if beta <= alpha:
                    break  # Beta cut-off
            return max_eval, best_move
        else:
            min_eval = math.inf
            for move in legal_moves:
                board.push(move) # simuleer de zet
                eval, _ = self.minimax(board, depth - 1, alpha, beta, True)
                board.pop() # undo move

                if eval < min_eval:
                    min_eval = eval
                    best_move = move

                beta = min(beta, eval)
                if beta <= alpha:
                    break  # Alpha cut-off
            return min_eval, best_move

    def get_best_move(self, checker_game, maximizing=True):
        # bereken de optimale zet voor de AI, geeft matrix coördinaten van de zet terug
        _, best_move = self.minimax(
            board = checker_game.rules_engine,
            depth = self.depth,
            alpha = -math.inf,
            beta = math.inf,
            maximizing_player = maximizing
        )

        if best_move is None:
            return None  # Geen geldige zet gevonden

        # veldnummers omzetten naar matrix coördinaten via game.py
        from_pos = best_move.steps_move[0]
        to_pos = best_move.steps_move[-1]
        from_rc = checker_game.pos_to_row_col(from_pos)
        to_rc = checker_game.pos_to_row_col(to_pos)

        return from_rc, to_rc
