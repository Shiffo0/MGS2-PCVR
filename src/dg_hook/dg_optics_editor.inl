/* Versioned editor file: magic, then 3 little-endian float rows (14, 15, 21).
   The XR worker owns file I/O; animation and draw only copy a numeric row. */
typedef struct { float shift[3], wrist[3], flex[10]; } OpticEdit;
typedef struct { char magic[4]; OpticEdit item[3]; } OpticEditFile;
static SRWLOCK optic_edit_lock=SRWLOCK_INIT;
static OpticEditFile optic_edits;

static OpticEdit optic_edit_get(int id)
{
    int i=id==14?0:id==15?1:2;
    OpticEdit row;
    AcquireSRWLockShared(&optic_edit_lock);
    row=optic_edits.item[i];
    ReleaseSRWLockShared(&optic_edit_lock);
    return row;
}

static int optic_edit_valid(const OpticEditFile *file)
{
    if(memcmp(file->magic,"OP01",4))return 0;
    for(int i=0;i<3;i++){
        const OpticEdit *p=&file->item[i];
        for(int k=0;k<3;k++)
            if(!(fabs(p->shift[k])<=150 && fabs(p->wrist[k])<=180))return 0;
        for(int k=0;k<10;k++)
            if(!(fabs(p->flex[k])<=120))return 0;
    }
    return 1;
}

static void optic_edit_poll(void)
{
    static ULONGLONG next;
    static wchar_t path[MAX_PATH];
    ULONGLONG now=GetTickCount64();
    if(now<next)return;
    next=now+250;
    if(!path[0]){
        wchar_t exe[MAX_PATH],*leaf;
        DWORD n=GetModuleFileNameW(NULL,exe,MAX_PATH);
        if(!n || n>=MAX_PATH || !(leaf=wcsrchr(exe,L'\\')))return;
        leaf[1]=0;
        if(_snwprintf_s(path,MAX_PATH,_TRUNCATE,L"%lsmgs2_optics.pose",exe)<0){path[0]=0;return;}
    }
    OpticEditFile candidate={0};
    FILE *f;
    if(!_wfopen_s(&f,path,L"rb")){
        int valid=fread(&candidate,1,sizeof candidate,f)==sizeof candidate &&
                  fgetc(f)==EOF && !ferror(f) && optic_edit_valid(&candidate);
        fclose(f);
        if(!valid)return;
    } else if(errno!=ENOENT)return;
    AcquireSRWLockExclusive(&optic_edit_lock);
    optic_edits=candidate;
    ReleaseSRWLockExclusive(&optic_edit_lock);
}
