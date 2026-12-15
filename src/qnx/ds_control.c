/* Run from the deployed binary directory. One locally owned launcher.
 * Signed UDP on the host-only adapter. A mutation consumes a random challenge. */
#include <arpa/inet.h>
#include <sys/socket.h>
#include <sys/wait.h>
#include <sys/select.h>
#include <openssl/hmac.h>
#include <openssl/rand.h>
#include <signal.h>
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <time.h>

static volatile sig_atomic_t closing;
static int linkfd=-1, udp;
static pid_t child;
static char key[65], nonce[33], run[32]="-";
static const char *state="idle";
static time_t issued;

static void stop(int sig) { (void)sig; closing=1; }
static time_t seconds(void) {
    struct timespec now;
    clock_gettime(CLOCK_MONOTONIC,&now);
    return now.tv_sec;
}
static void hex(char *out,const unsigned char *bytes,int n) {
    for(int i=0;i<n;i++) sprintf(out+2*i,"%02x",bytes[i]);
}
static int sign_text(char out[65],const char *body) {
    unsigned char digest[32];
    if(!HMAC(EVP_sha256(),key,64,(const unsigned char *)body,strlen(body),digest,NULL)) return -1;
    hex(out,digest,32);
    return 0;
}
static int challenge(void) {
    unsigned char bytes[16];
    if(RAND_bytes(bytes,sizeof(bytes))!=1) return -1;
    hex(nonce,bytes,16);
    issued=seconds();
    return 0;
}
static int readable(int fd,int ms) {
    fd_set set;
    FD_ZERO(&set);
    FD_SET(fd,&set);
    struct timeval t={ms/1000,(ms%1000)*1000};
    return select(fd+1,&set,NULL,NULL,&t)>0;
}
static void reap(void) {
    int status;
    if(child>0 && waitpid(child,&status,WNOHANG)==child) {
        child=0;
        close(linkfd);
        linkfd=-1;
        state=WIFEXITED(status)&&WEXITSTATUS(status)==0?"completed":"failed";
    }
}
static const char *finish(void) {
    if(!child) return "inactive";
    if(kill(child,SIGTERM)<0 && errno!=ESRCH) return "signal_error";
    state="stopping";
    time_t end=seconds()+26;
    while(child && seconds()<end) {
        reap();
        if(child) usleep(50000);
    }
    return child?"timeout":!strcmp(state,"completed")?"ok":"failed";
}
static const char *launch(char *id,char *mode,char *scenario,char *duration) {
    int pair[2];
    if(child) return "busy";
    if(strlen(mode)!=1 || !strchr("ABC",*mode) || strlen(duration)>4 ||
       !*duration || strspn(duration,"0123456789")!=strlen(duration) ||
       atoi(duration)<1 || atoi(duration)>3600 || !*scenario || strlen(scenario)>32 ||
       strspn(scenario,"ABCDEFGHIJKLMNOPQRSTUVWXYZ_")!=strlen(scenario)) return "invalid";
    /* Launcher enforces its scenario allowlist before any plant is created. */
    if(socketpair(AF_UNIX,SOCK_STREAM,0,pair)) return "socket_error";
    snprintf(run,sizeof(run),"%s-%s",mode,id);
    child=fork();
    if(child==0) {
        char fd[16];
        close(udp);
        close(pair[0]);
        snprintf(fd,sizeof(fd),"%d",pair[1]);
        int protect=*mode=='C';
        char *args[]={"ds_launcher","--control-fd",fd,"--experiment-id",run,
            "--duration-s",duration,"--mode",*mode=='A'?"normal":"fault",
            "--scenario",scenario,"--friction","0.65",
            "--supervisor-mode",protect?"intervention":"monitor",
            "--auto-supervision",protect?"on":"off",
            "--inject-period-ms","20","--inject-work-ms","10",
            "--infotainment-period-ms","20","--infotainment-work-ms","8",NULL};
        execv("./ds_launcher",args);
        _exit(127);
    }
    close(pair[1]);
    if(child<0) { child=0; close(pair[0]); state="failed"; return "fork_error"; }
    linkfd=pair[0];
    char ack;
    if(!readable(linkfd,17000) || read(linkfd,&ack,1)!=1 || ack!='R') {
        finish();
        if(!child) state="failed";
        return "startup_failed";
    }
    state="running";
    return "ok";
}
static const char *execute(char *id,char *cmd) {
    char *p=cmd;
    char *action=strsep(&p," ");
    if(!strcmp(action,"start") && p) {
        char *mode=strsep(&p," ");
        if(!p) return "invalid";
        char *scenario=strsep(&p," ");
        return p?launch(id,mode,scenario,p):"invalid";
    }
    if(!strcmp(action,"stop") && !p) return finish();
    if(strcmp(action,"work") || !p || strlen(p)!=1 || *p<'0'||*p>'5') return "invalid";
    if(!child || strcmp(state,"running")) return "inactive";
    char ack;
    if(write(linkfd,p,1)!=1 || !readable(linkfd,10000) || read(linkfd,&ack,1)!=1) {
        /* A late byte must never acknowledge the next operation. */
        finish();
        return "link_error";
    }
    return ack=='K'?"ok":"workload_failed";
}
int main(int argc,char **argv) {
    const char *secret=getenv("DS_CONTROL_KEY");
    struct sockaddr_in local={.sin_family=AF_INET,.sin_port=htons(5006)},peer;
    struct in_addr allowed;
    if(argc!=3 || !secret || strlen(secret)!=64 || strspn(secret,"0123456789abcdef")!=64 ||
       inet_pton(AF_INET,argv[1],&local.sin_addr)!=1 || !local.sin_addr.s_addr ||
       inet_pton(AF_INET,argv[2],&allowed)!=1 || challenge()) {
        fprintf(stderr,"Set DS_CONTROL_KEY (64 lowercase hex), run ./ds_control VM_IP WINDOWS_IP\n");
        return 1;
    }
    strcpy(key,secret);
    unsetenv("DS_CONTROL_KEY");
    signal(SIGINT,stop); signal(SIGTERM,stop); signal(SIGPIPE,SIG_IGN);
    udp=socket(AF_INET,SOCK_DGRAM,0);
    if(udp<0 || bind(udp,(struct sockaddr *)&local,sizeof(local))) { perror("control bind"); return 1; }
    char last[65]="", cached[256]="", last_id[17]="";
    fprintf(stderr,"[CONTROL] listening %s:5006 peer=%s\n",argv[1],argv[2]);
    while(!closing) {
        reap();
        if(!readable(udp,200)) continue;
        char buf[256],mac[65],answer[256];
        socklen_t len=sizeof(peer);
        ssize_t n=recvfrom(udp,buf,sizeof(buf),0,(struct sockaddr *)&peer,&len);
        if(n<88 || (size_t)n>=sizeof(buf) || peer.sin_addr.s_addr!=allowed.s_addr ||
           memchr(buf,0,n) || buf[64]!=' ') continue;
        buf[n]=0;
        char *id=buf+65;
        if(sign_text(mac,id) || CRYPTO_memcmp(mac,buf,64) || id[16]!=' ' ||
           strspn(id,"0123456789abcdef")!=16) continue;
        id[16]=0;
        char *cmd=id+17;
        reap();
        if(!strcmp(last,mac)) strcpy(answer,cached);
        else {
            int status=!strcmp(cmd,"status");
            const char *result="ok";
            int consumed=0;
            if(status) {
                if(seconds()-issued>10 && challenge()) break;
            } else if(!strcmp(last_id,id) || strlen(cmd)<34 || cmd[32]!=' ' ||
                      strncmp(cmd,nonce,32) || seconds()-issued>15) result="expired";
            else {
                if(challenge()) break;
                consumed=1;
                result=execute(id,cmd+33);
                fprintf(stderr,"[CONTROL] id=%s run=%s result=%s state=%s\n",id,run,result,state);
            }
            snprintf(answer+65,sizeof(answer)-65,"ack %s %s %s %s %s",id,result,state,run,nonce);
            if(sign_text(answer,answer+65)) break;
            answer[64]=' ';
            if(consumed) { strcpy(last,mac); strcpy(last_id,id); strcpy(cached,answer); }
        }
        sendto(udp,answer,strlen(answer),0,(struct sockaddr *)&peer,len);
    }
    close(udp);
    if(child) finish();
    while(child) { reap(); usleep(50000); }
    return closing?0:1;
}
