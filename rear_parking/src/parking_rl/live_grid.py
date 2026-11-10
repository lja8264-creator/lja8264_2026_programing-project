"""Four independent training logs in one read-only Gymnasium window."""
import argparse
import json
import math
from pathlib import Path
import time
from .env import load_config
from .live_view import TrainingReplay,learner_status,resolve_run,wait_for_run

COLORS=((98,182,255),(80,218,179),(186,153,255),(255,188,104),(255,137,170),(192,221,100),(93,216,232),(239,215,133))
REASONS={'running':'진행 중','success':'주차 성공','timeout':'시간 초과','out_of_bounds':'영역 이탈','collision':'충돌'}


class ReplayGrid:
    def __init__(self,run):
        self.run=Path(run);count=min(16,int(load_config(self.run/'initial/config.yaml')['training'].get('num_envs',1)))
        self.replays=[TrainingReplay(self.run,env_id=i) for i in range(count)]
        self.follow=[True]*count;self.paused=False;self.next_replay=0.
        for replay in self.replays:replay.env.render_mode='rgb_array'

    def update(self,now=None):
        now=time.monotonic() if now is None else now
        slow_due=now>=self.next_replay
        for i,replay in enumerate(self.replays):
            replay.poll()
            if self.paused:continue
            if self.follow[i]:replay.follow(logged_state=True)
            elif slow_due:replay.advance_slow()
        if slow_due:self.next_replay=now+self.replays[0].config['simulation']['dt']

    def latest(self):self.follow=[True]*len(self.replays);self.paused=False

    def recorded(self):
        for i,replay in enumerate(self.replays):
            if replay.capture_slow_replay():self.follow[i]=False
        self.paused=False;self.next_replay=time.monotonic()

    def toggle_map(self):
        for replay in self.replays:replay.env.full_map_view=not replay.env.full_map_view

    def snapshot(self):
        rows=[]
        for i,replay in enumerate(self.replays):
            ready=replay.current is not None
            row=dict(env_id=i,ready=ready,mode='latest_recorded_state' if self.follow[i] else 'recorded_episode')
            if ready:
                row.update(target=replay.current['target_id'],state=replay.env.state.to_dict(),local_step=replay.cursor,
                    global_step=int(replay.rows[-1].get('global_step',replay.cursor)) if self.follow[i] and replay.rows else None,
                    reason=(replay.info or {}).get('reason','running'))
            rows.append(row)
        return rows

    def close(self):
        for replay in self.replays:replay.close(close_display=False)


class GridWindow:
    def __init__(self,size):
        import pygame
        self.pygame=pygame;pygame.display.init();pygame.font.init()
        self.screen=pygame.display.set_mode(size,pygame.RESIZABLE);self.cache={}
        font=Path('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc')
        path=str(font) if font.exists() else None
        self.title=pygame.font.Font(path,23);self.font=pygame.font.Font(path,18);self.small=pygame.font.Font(path,15)

    def text(self,value,position,color=(230,236,245),small=False):
        self.screen.blit((self.small if small else self.font).render(str(value),True,color),position)

    def draw(self,grid,status):
        pg=self.pygame;width,height=self.screen.get_size();self.screen.fill((17,23,32))
        self.screen.blit(self.title.render(f'PPO 주차 · {len(grid.replays)}개 환경',True,(239,245,255)),(18,10))
        label=status['label']
        if status['phase'].startswith('validating'):
            self.text('검증 중 · 각 칸은 최근 학습 상태입니다. R 키로 각 환경의 최근 시도를 재생할 수 있어요.',(18,45),(255,208,125))
        elif status['training'] is False:self.text('학습이 정지되었습니다. 최근 기록을 표시합니다.',(18,45),(255,168,140))
        else:self.text('각 환경의 실제 학습 기록 · 파랑: 차량 / 초록: 목표 칸',(18,45),(165,187,215))
        self.text(label,(width-650,17),(170,209,246),small=True)
        gap=12;top=82;footer=38
        count=len(grid.replays);columns=4 if count>4 else 2 if count>1 else 1;rows=math.ceil(count/columns)
        cell_w=(width-(columns+1)*gap)//columns;cell_h=(height-top-footer-gap*rows)//rows
        for i in range(count):
            color=COLORS[i%len(COLORS)]
            x=gap+(i%columns)*(cell_w+gap);y=top+(i//columns)*(cell_h+gap)
            rect=pg.Rect(x,y,cell_w,cell_h)
            pg.draw.rect(self.screen,(26,35,47),rect,border_radius=9)
            pg.draw.rect(self.screen,color,rect,width=2,border_radius=9)
            self.text(f'환경 {i+1}',(x+13,y+8),color)
            if i>=len(grid.replays):
                self.text('실행되지 않은 환경',(x+14,y+45),(145,162,181));continue
            replay=grid.replays[i]
            if replay.current is None:
                self.text('첫 학습 기록을 기다리는 중…',(x+14,y+45));continue
            mode='최신 학습 기록' if grid.follow[i] else '최근 시도 재생'
            if grid.paused:mode+=' · 화면 일시정지'
            self.text(f'{replay.current["target_id"]}  ·  {mode}',(x+86,y+10),small=True)
            state=replay.env.state;gear='D' if state.gear==1 else 'R' if state.gear==-1 else 'P'
            self.text(f'{gear}  {abs(state.speed)*3.6:.2f} km/h   ·   조향 {math.degrees(state.steer):+.1f}°   ·   {replay.env.elapsed:.1f}초',
                      (x+13,y+38),(202,216,234),small=True)
            # Reuse the real Gym renderer offscreen. It never opens child windows.
            replay.env.render_mode='rgb_array'
            key=(str(grid.run),replay.cursor,replay.env.full_map_view,tuple(state.pose()),state.speed,state.steer)
            if self.cache.get(i,{}).get('key')!=key:
                replay.env.render()
                map_image=replay.env.screen.subsurface(pg.Rect(0,130,960,565)).copy()
                self.cache[i]=dict(key=key,image=map_image)
            image=self.cache[i]['image'];available=pg.Rect(x+8,y+66,cell_w-16,cell_h-100)
            factor=min(available.w/image.get_width(),available.h/image.get_height())
            size=(max(1,int(image.get_width()*factor)),max(1,int(image.get_height()*factor)))
            surface=pg.transform.smoothscale(image,size)
            self.screen.blit(surface,(available.centerx-size[0]//2,available.centery-size[1]//2))
            reason=(replay.info or {}).get('reason','running');color=(118,232,158) if reason=='success' else (183,198,218)
            step=int(replay.rows[-1].get('global_step',replay.cursor)) if grid.follow[i] and replay.rows else replay.cursor
            self.text(f'{REASONS.get(reason,reason)}  ·  누적 스텝 {step:,}',(x+13,y+cell_h-27),color,small=True)
        self.text('R 최근 시도 재생   V 최신 기록   P 화면 일시정지   M 전체 지도   ESC 창 닫기',(18,height-29),(181,199,221),small=True)
        pg.display.set_caption(f'PPO parking - {count} environments | {status["label"]}')
        pg.display.flip()


def main():
    import pygame
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--run',required=True)
    parser.add_argument('--ready-file');parser.add_argument('--screenshot-file');parser.add_argument('--max-frames',type=int)
    args=parser.parse_args();run=wait_for_run(args.run);grid=ReplayGrid(run)
    pygame.display.init();desktop=pygame.display.get_desktop_sizes()[0]
    window=GridWindow((min(1600,max(900,desktop[0]-64)),min(960,max(700,desktop[1]-100))))
    clock=pygame.time.Clock();frames=0;status={};next_status=0.;running=True;ready_written=False
    try:
        while running:
            latest=resolve_run(args.run)
            if latest!=grid.run and (latest/'initial/metadata.json').exists():
                grid.close();grid=ReplayGrid(latest);window.cache.clear()
            for event in pygame.event.get():
                if event.type==pygame.QUIT:running=False
                elif event.type==pygame.KEYDOWN:
                    if event.key==pygame.K_ESCAPE:running=False
                    elif event.key==pygame.K_p:grid.paused=not grid.paused
                    elif event.key==pygame.K_r:grid.recorded()
                    elif event.key==pygame.K_v:grid.latest()
                    elif event.key==pygame.K_m:grid.toggle_map()
                elif event.type==pygame.VIDEORESIZE:
                    window.screen=pygame.display.set_mode((max(900,event.w),max(700,event.h)),pygame.RESIZABLE)
            if not running:break
            grid.update()
            if time.monotonic()>=next_status:
                status=learner_status(args.run,grid.run);next_status=time.monotonic()+1.
            window.draw(grid,status);frames+=1
            if not ready_written and all(row['ready'] for row in grid.snapshot()):
                if args.screenshot_file:pygame.image.save(window.screen,args.screenshot_file)
                if args.ready_file:
                    count=len(grid.replays);columns=4 if count>4 else 2 if count>1 else 1;rows=math.ceil(count/columns)
                    Path(args.ready_file).write_text(json.dumps(dict(window_created=True,layout=f'{columns}x{rows}',run=str(grid.run),
                        size=list(window.screen.get_size()),environments=grid.snapshot(),learner_status=status),indent=2)+'\n')
                ready_written=True
            if args.max_frames is not None and frames>=args.max_frames:break
            clock.tick(8)
    finally:grid.close();pygame.display.quit()


if __name__=='__main__':main()
