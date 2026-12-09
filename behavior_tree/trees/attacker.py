from behavior_tree import *

# --- PARA O RESTO DO TIME, O KICKOFF É UMA POSIÇÃO FIXA E ESPAÇADA ---
qualquer_kickoff = Selector([ConditionIsOurPrepareKickoff(), ConditionIsEnemyPrepareKickoff()])

def build_attacker_tree(enable_utility=True, enable_shielding=True):
    ramo_emergencia = Sequence([ConditionIsHalted(), ActionStopMotors()])
    
    # O Atacante é o único com comportamento diferente
    ramo_kickoff_nosso = Sequence([ConditionIsOurPrepareKickoff(), ActionPrepareKickoff()])
    # Na saída do inimigo, fica a 80cm da bola, perfeitamente fora do círculo central de 50cm!
    ramo_kickoff_deles = Sequence([ConditionIsEnemyPrepareKickoff(), ActionPositionForKickoff(0.8, 0.0)])

    cobrar_falta = Sequence([ # (Seu bloco cobrar_falta antigo continua igualzinho aqui) ...
        ConditionIsOurFreeKick(),
        Selector([
            Sequence([ConditionIsNearBall(), ConditionIsPassClear(), ActionPassBall()]),
            Sequence([ConditionIsNearBall(), ActionCrossToBox()]), 
            ActionGoToBall() 
        ])
    ])
    
    receber_passe = Sequence([ConditionIsPassArriving(), ActionInterceptPass()])
    shot_cond = ConditionEvaluateShot() if enable_utility else ConditionIsPathClear()
    tentar_finalizar = Sequence([ConditionIsNearBall(), ConditionIsInShootingZone(), shot_cond, ActionAimAndShoot()])
    # 1. Se houver passe tático aprovado (alas livres, apoios ou frente com score >= 0.50), PASSA IMEDIATAMENTE
    pass_cond = ConditionEvaluatePass(only_forward=False) if enable_utility else ConditionIsPassClear()
    tentar_passe = Sequence([ConditionIsNearBall(), pass_cond, ActionPassBall()])
    # 2. Se houver marcador pressionando a bola e sem passe imediato, ativa blindagem com o corpo
    proteger_bola = Sequence([ConditionIsNearBall(), ConditionIsUnderPressure(), ActionShieldBall()])
    # 3. Se livre de pressão (ou após blindar), tenta achar ângulo na área ou conduzir para o gol
    achar_angulo = Sequence([ConditionIsNearBall(), ConditionIsInShootingZone(), ActionFindShootingAngle()])
    tentar_conduzir = Sequence([ConditionIsNearBall(), ActionSmartDribble()])
    buscar_bola = ActionGoToBall()

    ofensivo_children = [receber_passe, tentar_finalizar, tentar_passe]
    if enable_shielding:
        ofensivo_children.append(proteger_bola)
    ofensivo_children.extend([achar_angulo, tentar_conduzir, buscar_bola])

    ramo_ofensivo = Sequence([
        Selector([ConditionIsGameRunning(), ConditionIsOurFreeKick()]),
        Selector(ofensivo_children)
    ])

    return Selector([ramo_emergencia, ramo_kickoff_nosso, ramo_kickoff_deles, Sequence([ConditionIsEnemyFreeKick(), ActionMarkEnemy(6)]), cobrar_falta, ramo_ofensivo])

def build_atacante_apoio_tree(lado_y, indice_marcacao, angulo_falta, enable_free_space=True):
    receber_passe = Sequence([ConditionIsPassArriving(), ActionInterceptPass()])
    if enable_free_space:
        posicionar_livre = Sequence([ConditionEvaluateFreeSpace(side_y=lado_y), ActionPositionForPass(lado_y, use_free_space=True)])
        ramo_ofensivo = Sequence([ConditionIsGameRunning(), Selector([receber_passe, posicionar_livre, ActionPositionForPass(lado_y, use_free_space=True)])])
    else:
        ramo_ofensivo = Sequence([ConditionIsGameRunning(), Selector([receber_passe, ActionPositionForPass(lado_y, use_free_space=False)])])
    
    return Selector([
        Sequence([ConditionIsHalted(), ActionStopMotors()]),
        # NOVO: Espaçados 1.5 metros para trás, abertos nas alas
        Sequence([qualquer_kickoff, ActionPositionForKickoff(1.5, lado_y)]), 
        Sequence([ConditionIsEnemyFreeKick(), ActionMarkEnemy(indice_marcacao)]),
        Sequence([ConditionIsOurFreeKick(), ActionPositionForShortPass(angulo_falta, 1.5)]),
        ramo_ofensivo,
        ActionStopMotors() 
    ])