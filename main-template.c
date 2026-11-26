#include "airport.h"
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <pthread.h>
#include <errno.h>
#include <time.h>

#define HYPERPERIODE 12 //initialisation de la durée d'une hyperperiode
airport_t *airport;
volatile sig_atomic_t total_planes = 0; //Représente le nombre total d'avions signalés
volatile sig_atomic_t landed_planes = 0; //Représente le nombre total d'avions atteris
volatile sig_atomic_t airport_closed = 0;//Variable initialisée a O,elle passe a 1 quand l'aéroport ferme
struct timespec t0;//Représente l'horloge utilsiée pour les threads
pthread_t thread_inspection;//Thread d'inspection
pthread_t thread_landing;//Thread d'atterrissage
pthread_t thread_snow_removal;//Thread de déneigement
static const int inspection_steps[] = {0, 4, 9};//Représente les differents pas de démarrage du thread d'inspection
static const size_t number_of_inspection_steps = sizeof(inspection_steps) / sizeof(inspection_steps[0]);//Représente le nombre de réveils du thread d'inspection dans une hyperperiode
static const int landing_steps[] = {1, 2, 7, 8};//Représente les differents pas de démarrage du thread d'atterrissage
static const size_t number_of_landing_steps = sizeof(landing_steps) / sizeof(landing_steps[0]);//Représente le nombre de réveils du thread d'atterrissage dans une hyperperiode
static const int snow_steps[] = {3, 5, 6};//Représente les differents pas de démarrage du thread de déneigement
static const size_t number_of_snow_steps = sizeof(snow_steps) / sizeof(snow_steps[0]);//Représente le nombre de réveils du thread de déneigement dans une hyperperiode

//--------------------------------------------------------------------------------------------------|
//               Utilisation de la structure watchdog des fonctions faites en TP                    |
//--------------------------------------------------------------------------------------------------|
timer_t watchdog(void) {
    struct sigevent se = {0};
    se.sigev_notify = SIGEV_SIGNAL;
    se.sigev_signo = SIGALRM;
    se.sigev_value.sival_int = 0;

    timer_t timer_id;
    timer_create(CLOCK_REALTIME, &se, &timer_id);
    return timer_id;
}

timer_t watchdog_function(void (*fonction)(union sigval)) {
    struct sigevent se = {0};
    se.sigev_notify = SIGEV_THREAD;
    se.sigev_notify_function = fonction;
    se.sigev_value.sival_int = 0;
    se.sigev_notify_attributes = NULL;

    timer_t timer_id;
    timer_create(CLOCK_REALTIME, &se, &timer_id);
    return timer_id;
}

void pet_watchdog(timer_t timer_id, int duration) {
    struct itimerspec ts;
    ts.it_interval.tv_sec = 0;
    ts.it_interval.tv_nsec = 0;
    ts.it_value.tv_sec = duration / 1000;
    ts.it_value.tv_nsec = (duration % 1000) * 1000000;
    timer_settime(timer_id, 0, &ts, NULL);
}
static void add_to_time(struct timespec *t, unsigned int delay, const struct timespec *start) {
    if (start != NULL) {
        t->tv_sec = start->tv_sec;
        t->tv_nsec = start->tv_nsec;
    }
    t->tv_sec += delay / 1000;
    t->tv_nsec += (delay % 1000) * 1000000;
    if (t->tv_nsec >= 1000000000) {
        t->tv_sec += 1;
        t->tv_nsec -= 1000000000;
    }
}

static void delay_until(const struct timespec *start, unsigned int delay) {
    struct timespec end;
    add_to_time(&end, delay, start);
    while (clock_nanosleep(CLOCK_REALTIME, TIMER_ABSTIME, &end, NULL) == EINTR) {
    }
}
//--------------------------------------------------------------------------------------------------|
//--------------------------------------------------------------------------------------------------|

//gestion du signal le plus simple possible(on incrémente de 1 le nombre d'avions total a chaque arrivée du signal)
static void on_plane(int sig) {
    (void)sig;
    total_planes +=1;
}

static void* inspection_thread(void* arg){
    (void) arg;
    int num_hyperperiode=1;  //A quelle hyperperiode est le thread
    size_t part_of_ordonnancement=0;  //A quelle tranche de son ordonnancement est le thread
    //Tant que l'aeroport n'est pas fermé on continue l'ordonnancement
    while (!airport_closed){
        //Calcul du prochain pas auquel le thread devra etre actif
        long step = (num_hyperperiode -1) * HYPERPERIODE + inspection_steps[part_of_ordonnancement];
        //Si le nombre de pas est plus grand ou egal que le nombre de pas d'une journée on arrete
        if (step >= OPENING_STEPS){
            break;
        }
        //On réveil le thread au temps t0 + step * STEP_TIME
        delay_until(&t0, (unsigned int)(step * STEP_TIME)); 
        //On vérifie que l'aeroport ne se soit pas fermé pendant l'endormissement
        if (airport_closed){
            break;
        }
        //Le thread réalise sa partie de son ordonnacement (représentation : carré dans la partie analyse de l'ordonnancement)
        error_t res = inspect_runway(airport);
        //On arrete si on a remarqué une fermeture ou une collision
        if (res == AIRPORT_CLOSED || res == COLLISION){
            break;
        }
        //On arrete si on a remarqué un autre évènement
        if (res != OK){
            fprintf(stderr, "Inspection : erreur %d\n", res);
            break;
        }
        //On incrémente de le petit carré que le thread devra traiter ensuite
        part_of_ordonnancement++;
        //Si le nombre de petit carré est égal au nombre de petits carré de l'inspection dans une hyperperiode on repasse a 0 la variable
        //et on incrémente de 1 num_hyperperiode
        if (part_of_ordonnancement == number_of_inspection_steps){
            part_of_ordonnancement = 0;
            num_hyperperiode++;
        }
    }
    return NULL;
}
//Fonctionnement similaire au thread d'inspection donc pas forcément nécessaire de remettre les memes commentaires
static void *snow_thread(void *arg){
    (void)arg;
    int num_hyperperiode=1;
    size_t part_of_ordonnancement=0;
    while (!airport_closed){
        long step = (num_hyperperiode-1) * HYPERPERIODE + snow_steps[part_of_ordonnancement];
        if (step >= OPENING_STEPS){
            break;
        }
        delay_until(&t0, (unsigned int)(step * STEP_TIME));
        if (airport_closed){
            break;
        }
        error_t res = plow_step(airport);
        if (res == AIRPORT_CLOSED || res == COLLISION){
            break;
        }
        if (res != OK){
            fprintf(stderr, "Deneigement : erreur %d\n", res);
            break;
        }
        part_of_ordonnancement++;
        if (part_of_ordonnancement == number_of_snow_steps){
            part_of_ordonnancement = 0;
            num_hyperperiode++;
        }
    }
    return NULL;
}


static void watchdog_handler(union sigval sv){
    (void)sv;
    abort_landing(airport);
}

static void *landing_thread(void *arg){
    (void)arg;
    //On initialise le watchdog 
    timer_t watchdog = watchdog_function(watchdog_handler);
    //Meme fonctionnement que dans les deux autres threads
    int num_hyperperiode = 1;
    size_t part_of_ordonnancement = 0;
    //Représente la réussite des pas pour l'avion actuel
    unsigned int steps_succes = 0;
    //Meme fonctionnement que dans les deux autres threads
    while (!airport_closed){
        long step = (num_hyperperiode - 1) * HYPERPERIODE + landing_steps[part_of_ordonnancement];
        if (step >= OPENING_STEPS){
            break;
        }
        delay_until(&t0, (unsigned int)(step * STEP_TIME));
        if (airport_closed){
            break;
        }
        //On n'atterrit que s'il y a au moins un avion en attente
        if (total_planes > landed_planes){
            //Démarrage du watchdog juste avant le pas(par facilité vu que le temps d'un pas est censé 
            //durer STEP_TIME-JITTER en pratique et que le pas theorique est de STEP-TIME on choisit une valeur 
            //entre les 2 pour permettre un mini délai acceptable pour le watchdog et pas avoir de fausse erreur)
            pet_watchdog(watchdog, (int)(STEP_TIME - JITTER/2));
            error_t res = land_step(airport);
            //On désarme le watchodg
            pet_watchdog(watchdog, 0);
            //Si le pas s'est bien passé on augmente de 1 le nombre de pas réussis et si ce nombre est égal au nombre de pas
            //nécessaires pour un atterrissage on incremente landed_planes et on remet le nombre de pas réussis a 0
            if (res == OK){
                steps_succes++;
                if (steps_succes == LANDING_STEPS){
                    landed_planes++;
                    steps_succes = 0;
                }
            }
            //Un pas ne s'est pas produit en 400 ms donc on "renvoi du gaz" et on recommence au prochain creneau/pas disponible
            else if (res == LANDING_ABORTED){ 
                steps_succes = 0;
            }
            else if (res == AIRPORT_CLOSED || res == COLLISION){
                break;
            }
        }

        part_of_ordonnancement++;
        if (part_of_ordonnancement == number_of_landing_steps) {
            part_of_ordonnancement = 0;
            num_hyperperiode++;
        }
    }

    timer_delete(watchdog);
    return NULL;
}


int main(void){
    //Initialisation de l'aéroport en récupérant le résultat et vérifiant si tout s'est bien passé
    error_t airport_initialisation = init_airport(&airport);
    if (airport_initialisation != OK){
        fprintf(stderr, "Erreur d'initialisation de l'aeroport : %d\n", airport_initialisation);
        return EXIT_FAILURE;
    }
    //Installation du gestionnaire de signal avant d'ouvrir l'aéroport
    struct sigaction sa = {0};
    sa.sa_handler = on_plane;
    sigemptyset(&sa.sa_mask);
    sigaction(ARRIVAL_SIGNAL, &sa, NULL);

    //Ouverture de l'aéroport en récupérant le résultat et vérifiant si tout s'est bien passé
    error_t airport_open = open_airport(airport);
    if (airport_open != OK){
        fprintf(stderr, "Erreur open_airport : %d\n", airport_open);
        free_airport(airport);
        return EXIT_FAILURE;
    }
    //On donne a T0 la valeur du temps actuel(base pour appliquer les delais d'endormissement des threads)
    clock_gettime(CLOCK_REALTIME, &t0);

    //Lancement des 3 threads et gestion des possibles erreurs liés au lancement
    //(On libére les threads déjà lancés si on a une erreur sur l'un d'entre eux)
    int res = pthread_create(&thread_inspection, NULL, inspection_thread, NULL);
    if (res != 0){
        fprintf(stderr, "Erreur pendant la création du thread d'inspection : %s\n", strerror(res));
        free_airport(airport);
        return EXIT_FAILURE;
    }
    res = pthread_create(&thread_landing, NULL, landing_thread, NULL);
    if (res != 0){
        fprintf(stderr, "Erreur pendant la création du thread d'atterissage : %s\n", strerror(res));
        airport_closed = 1;
        pthread_join(thread_inspection, NULL);
        free_airport(airport);
        return EXIT_FAILURE;
    }
    res = pthread_create(&thread_snow_removal, NULL, snow_thread, NULL);
    if (res != 0){
        fprintf(stderr, "Erreur pendant la création du thread de déneigement : %s\n", strerror(res));
        airport_closed = 1;
        pthread_join(thread_inspection, NULL);
        pthread_join(thread_landing, NULL);
        free_airport(airport);
        return EXIT_FAILURE;
    }
    //On attend la fermeture de l'aéroport et on stocke le resultat de la fermeture dans outcome + hestion des erreurs
    outcome_t outcome;
    error_t error = wait_airport_closed(airport, &outcome);
    if (error != OK){
        fprintf(stderr, "Erreur pour l'attente de la fermeture de l'aéroport : %d\n", error);
        airport_closed = 1;
        pthread_join(thread_inspection, NULL);
        pthread_join(thread_landing, NULL);
        pthread_join(thread_snow_removal, NULL);
        free_airport(airport);
        return EXIT_FAILURE;
    }
    
    //Passage a 1 de airport_closed afin d'arreter la boucle des threads
    airport_closed=1;
    //On libère les threads
    pthread_join(thread_inspection, NULL);
    pthread_join(thread_landing, NULL);
    pthread_join(thread_snow_removal, NULL);
    //On récupere le résultat de la fermeture et on affiche le résultat correspondant
    if (outcome == DAY_COMPLETED){
        printf("Fin de la jounée");
    }
    else{
        printf("Fermeture plus tot que prévu du a un crash ou trop d'accident");
    }
    //On libère l'aéroport et on retourne EXIT_SUCCES OU EXIT_FAILURE en fonction des resultats des operations wait et free
    error = free_airport(airport);
    if (error != OK){
        fprintf(stderr, "Erreur free_airport (code %d)\n", error);
        return EXIT_FAILURE;
    }
    return EXIT_SUCCESS;
}